package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.control.DriveMath;

import static org.firstinspires.ftc.teamcode.Constants.STICK_DEADBAND;
import static org.firstinspires.ftc.teamcode.Constants.Drive.*;

/** Four-wheel mecanum drive with a separate driver heading reference for field control. */
public final class Drive implements RobotPose {
    private final DcMotor[] wheels;
    private double[] command = new double[4];
    private GoBildaPinpointDriver pinpoint;
    private double x, y, heading, driverZero;
    private boolean ready;
    private String status = "Not configured";

    /** Call while stationary. The Pinpoint resets its pose and calibrates the IMU here only. */
    public Drive(HardwareMap map) {
        this(map, true);
    }

    /** Four motors only. Skip Pinpoint lookup, reset and calibration for manual testing. */
    public static Drive wheelsOnly(HardwareMap map) {
        return new Drive(map, false);
    }

    private Drive(HardwareMap map, boolean usePinpoint) {
        wheels = new DcMotor[] {
                motor(map, FRONT_LEFT, REVERSE_LEFT), motor(map, FRONT_RIGHT, REVERSE_RIGHT),
                motor(map, BACK_LEFT, REVERSE_LEFT), motor(map, BACK_RIGHT, REVERSE_RIGHT)
        };
        if (!usePinpoint) return;
        try {
            pinpoint = map.tryGet(GoBildaPinpointDriver.class, PINPOINT);
            if (pinpoint == null) return;
            pinpoint.setOffsets(X_POD_LEFT_MM, Y_POD_FORWARD_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(
                    REVERSE_X_POD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD,
                    REVERSE_Y_POD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
            status = "Calibrating";
        } catch (RuntimeException e) {
            pinpoint = null;
            status = "Initialization failed: " + e.getMessage();
        }
    }

    private static DcMotor motor(HardwareMap map, String name, boolean reversed) {
        DcMotor motor = map.get(DcMotor.class, name);
        motor.setPower(0);
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    /** Read one consistent pose per loop. Never use the previous pose after a fault. */
    public void update() {
        ready = false;
        if (pinpoint == null) return;
        try {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus state = pinpoint.getDeviceStatus();
            status = state.name();
            if (state != GoBildaPinpointDriver.DeviceStatus.READY) return;
            x = pinpoint.getPosX(DistanceUnit.MM);
            y = pinpoint.getPosY(DistanceUnit.MM);
            heading = pinpoint.getHeading(AngleUnit.DEGREES);
            ready = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
            if (!ready) status = "Invalid pose";
        } catch (RuntimeException e) {
            status = "Read failed: " + e.getMessage();
        }
    }

    private static double stick(double value) {
        if (Math.abs(value) <= STICK_DEADBAND) return 0;
        return Math.copySign((Math.abs(value) - STICK_DEADBAND) / (1 - STICK_DEADBAND), value);
    }

    /** Shared raw gamepad mapping for the driver and the wheel-only test. */
    public void driveSticks(double leftY, double leftX, double rightX, boolean fieldRelative, double scale) {
        drive(stick(-leftY), stick(-leftX), stick(-rightX), fieldRelative, scale);
    }

    /** Field-relative requests stop on a sensor fault. Robot-relative control remains available. */
    public void drive(double forward, double left, double ccw, boolean fieldRelative, double scale) {
        if (fieldRelative && !ready) {
            stop();
            return;
        }
        command = DriveMath.wheelPowers(forward, left, ccw,
                fieldRelative ? heading - driverZero : 0, scale);
        for (int i = 0; i < wheels.length; i++) wheels[i].setPower(command[i]);
    }

    public void resetDriverHeading() {
        if (ready) driverZero = heading;
    }

    public void stop() {
        for (int i = 0; i < wheels.length; i++) {
            command[i] = 0;
            wheels[i].setPower(0);
        }
    }

    public void reportWheelCommands(Telemetry telemetry) {
        telemetry.addData("Wheel commands", "FL %+.2f | FR %+.2f | BL %+.2f | BR %+.2f",
                command[0], command[1], command[2], command[3]);
    }

    public boolean isReady() { return ready; }
    public double headingDeg() { return ready ? heading : Double.NaN; }
    public double xMm() { return ready ? x : Double.NaN; }
    public double yMm() { return ready ? y : Double.NaN; }

    public void report(Telemetry telemetry) {
        telemetry.addData("Pinpoint", status);
        if (ready) {
            telemetry.addData("Pose", "X %.0f mm | Y %.0f mm | yaw %.1f deg", x, y, heading);
        }
    }
}
