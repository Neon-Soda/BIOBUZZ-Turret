package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.control.DriveMath;

import static org.firstinspires.ftc.teamcode.Constants.Drive.*;

/** Four-wheel mecanum drive with a separate driver heading reference for field control. */
public final class Drive implements RobotPose {
    private final DcMotor[] wheels;
    private GoBildaPinpointDriver pinpoint;
    private double x, y, heading, driverZero;
    private boolean ready;
    private String status = "Not configured";

    /** Call while stationary. The Pinpoint resets its pose and calibrates the IMU here only. */
    public Drive(HardwareMap map) {
        wheels = new DcMotor[] {
                motor(map, FRONT_LEFT, REVERSE_LEFT), motor(map, FRONT_RIGHT, REVERSE_RIGHT),
                motor(map, BACK_LEFT, REVERSE_LEFT), motor(map, BACK_RIGHT, REVERSE_RIGHT)
        };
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

    /** Field-relative requests stop on a sensor fault. Robot-relative control remains available. */
    public void drive(double forward, double left, double ccw, boolean fieldRelative, double scale) {
        if (fieldRelative && !ready) {
            stop();
            return;
        }
        double[] power = DriveMath.wheelPowers(forward, left, ccw,
                fieldRelative ? heading - driverZero : 0, scale);
        for (int i = 0; i < wheels.length; i++) wheels[i].setPower(power[i]);
    }

    public void resetDriverHeading() {
        if (ready) driverZero = heading;
    }

    public void stop() {
        for (DcMotor wheel : wheels) wheel.setPower(0);
    }

    public boolean isReady() { return ready; }
    public double headingDeg() { return ready ? heading : Double.NaN; }
    public double xMm() { return ready ? x : Double.NaN; }
    public double yMm() { return ready ? y : Double.NaN; }

    public void report(Telemetry telemetry) {
        telemetry.addData("Pinpoint", status);
        if (ready) {
            telemetry.addData("Pose", "X %.0f mm | Y %.0f mm | yaw %.1f deg", x, y, heading);
        } else {
            telemetry.addLine("Field drive unavailable. Use robot-relative control.");
        }
    }
}
