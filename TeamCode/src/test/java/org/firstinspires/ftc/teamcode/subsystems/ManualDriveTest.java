package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.opmodes.DriveAuto;
import org.firstinspires.ftc.teamcode.opmodes.DriveTest;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.List;

import static org.firstinspires.ftc.teamcode.Constants.Drive.*;
import static org.junit.Assert.*;

public class ManualDriveTest {
    private final List<String> names = Arrays.asList(FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT);
    private final double[] output = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    private Drive drive() {
        return Drive.wheelsOnly(new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                throw new AssertionError("Unexpected device lookup: " + name);
            }

            @Override public <T> T get(Class<? extends T> type, String name) {
                int i = names.indexOf(name);
                assertTrue(i >= 0);
                assertEquals(DcMotor.class, type);
                return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] {type},
                        (proxy, method, args) -> {
                            switch (method.getName()) {
                                case "setPower": output[i] = (double) args[0]; break;
                                case "setMode": assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, args[0]); break;
                                case "setDirection":
                                    boolean reverse = i % 2 == 0 ? REVERSE_LEFT : REVERSE_RIGHT;
                                    assertEquals(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD, args[0]);
                                    break;
                                case "setZeroPowerBehavior": assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, args[0]); break;
                                default: throw new AssertionError("Unexpected wheel access: " + method);
                            }
                            return null;
                        }));
            }
        });
    }

    @Test public void opModeNamesClearlySeparateManualAndAutonomous() {
        assertEquals("BIOBUZZ Drive Test", DriveTest.class.getAnnotation(TeleOp.class).name());
        assertEquals("BIOBUZZ Straight Auto", DriveAuto.class.getAnnotation(Autonomous.class).name());
    }

    @Test public void rawSticksDriveFourMotorsWithoutPinpointOrMechanisms() {
        Drive drive = drive();
        double p = SLOW_SCALE;
        assertTrue(p > 0);
        assertArrayEquals(new double[4], output, 0);
        drive.driveSticks(-1, 0, 0, false, p);
        assertArrayEquals(new double[] {p, p, p, p}, output, 1e-9);
        drive.driveSticks(0, -1, 0, false, p);
        assertArrayEquals(new double[] {-p, p, p, -p}, output, 1e-9);
        drive.driveSticks(0, 0, 1, false, p);
        assertArrayEquals(new double[] {p, -p, p, -p}, output, 1e-9);
        drive.driveSticks(0, 0, 0, false, p);
        assertArrayEquals(new double[4], output, 0);
    }

    @Test public void powerIsBoundedAndStopsOnExitOrInvalidFieldRequest() {
        Drive drive = drive();
        drive.driveSticks(-1, 1, -1, false, SLOW_SCALE);
        for (double power : output) assertTrue(Math.abs(power) <= SLOW_SCALE + 1e-9);
        drive.stop();
        assertArrayEquals(new double[4], output, 0);
        drive.driveSticks(-1, 0, 0, true, SLOW_SCALE);
        assertArrayEquals(new double[4], output, 0);
    }
}
