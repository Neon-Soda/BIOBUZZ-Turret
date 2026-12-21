package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.control.ShotCalculator;
import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;

import static org.firstinspires.ftc.teamcode.Constants.BallPath.*;
import static org.junit.Assert.assertEquals;

public class EncoderWiringTest {
    private int rawTicks = 45863;
    private double velocityCommand, velocityReading;
    private DcMotor.RunMode mode;
    private DcMotor.Direction direction;

    @Test public void turretUsesRawCountsAndKeepsItsInitReference() {
        assertEquals(Constants.Drive.FRONT_LEFT, Constants.Turret.ENCODER_PORT);
        DcMotorController controller = device(DcMotorController.class, (proxy, method, args) -> {
            assertEquals("getMotorCurrentPosition", method.getName());
            assertEquals(0, args[0]);
            return rawTicks;
        });
        DcMotor frontLeft = device(DcMotor.class, (proxy, method, args) -> {
            switch (method.getName()) {
                case "getController": return controller;
                case "getPortNumber": return 0;
                default: throw new AssertionError("Unexpected drive motor access: " + method);
            }
        });

        TurretEncoder encoder = new TurretEncoder(frontLeft);
        assertEquals(0, encoder.deltaTicks());
        rawTicks += (int) (1743 * Constants.Turret.ENCODER_SIGN);
        assertEquals(30, ShotCalculator.turretDegrees(encoder.deltaTicks()), 0.02);
        rawTicks -= (int) (871 * Constants.Turret.ENCODER_SIGN);
        assertEquals(15, ShotCalculator.turretDegrees(encoder.deltaTicks()), 0.02);
        TurretEncoder nextInit = new TurretEncoder(frontLeft);
        assertEquals(0, nextInit.deltaTicks());
        assertEquals(15, ShotCalculator.turretDegrees(encoder.deltaTicks()), 0.02);
    }

    @Test public void transferUsesItsOwnVelocityLoopDuringCollectionAndReverse() {
        BallPath path = ballPath();
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, mode);
        assertEquals(REVERSE_TRANSFER ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD, direction);
        path.command(0, BallPath.Mode.COLLECT, true, false);
        assertTransfer(path, 0);
        path.command(DEPLOY_TIME_S, BallPath.Mode.COLLECT, true, false);
        assertTransfer(path, TRANSFER_RPM);
        path.command(DEPLOY_TIME_S + 0.1, BallPath.Mode.REVERSE, true, false);
        assertTransfer(path, -TRANSFER_RPM * REVERSE_SCALE);
        path.command(DEPLOY_TIME_S + 0.2, BallPath.Mode.IDLE, true, false);
        assertTransfer(path, 0);
    }

    @Test public void feedAndStopUseVelocityAndReportMeasuredRollerRpm() {
        BallPath path = ballPath();
        path.command(0, BallPath.Mode.FEED, false, false);
        assertTransfer(path, FEED_RPM);
        velocityReading = 0.8 * velocityCommand;
        assertEquals(0.8 * FEED_RPM, path.transferRpm(), 1e-6);
        path.stop();
        assertTransfer(path, 0);
    }

    private void assertTransfer(BallPath path, double rpm) {
        assertEquals(rpm, path.transferTargetRpm(), 1e-6);
        assertEquals(rpm * TRANSFER_RATIO * Constants.MOTOR_TICKS_PER_REV / 60, velocityCommand, 1e-6);
    }

    private BallPath ballPath() {
        // The SDK's typed lookup probes the Android device model even on a successful match.
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                return type.cast(get(name));
            }
        };
        map.put(TRANSFER, device(DcMotorEx.class, (proxy, method, args) -> {
            switch (method.getName()) {
                case "setPower": assertEquals(0, (double) args[0], 0); break;
                case "setDirection": direction = (DcMotor.Direction) args[0]; break;
                case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                case "setZeroPowerBehavior": break;
                case "setVelocity": velocityCommand = (double) args[0]; break;
                case "getVelocity": return velocityReading;
                default: throw new AssertionError("Unexpected transfer access: " + method);
            }
            return null;
        }));
        map.put(INTAKE, device(DcMotorEx.class, (proxy, method, args) -> null));
        for (String name : new String[] { ARM_LEFT, ARM_RIGHT, RAMP, GATE }) {
            map.put(name, device(Servo.class, (proxy, method, args) -> null));
        }
        return new BallPath(map);
    }

    private static <T> T device(Class<T> type, InvocationHandler handler) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] { type },
                (proxy, method, args) -> {
                    if (method.getName().equals("hashCode")) return System.identityHashCode(proxy);
                    if (method.getName().equals("equals")) return proxy == args[0];
                    return handler.invoke(proxy, method, args);
                }));
    }
}
