package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.subsystems.RobotPose;

import java.util.function.BooleanSupplier;

import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;

/** Sole owner of the wheels and Pinpoint updates during a Pedro autonomous run. */
public final class PedroDrive implements RobotPose {
    private final GoBildaPinpointDriver pinpoint;
    private final PinpointLocalizer localizer;
    private final Follower follower;
    private boolean invalidPower;

    public PedroDrive(HardwareMap map, BooleanSupplier active) {
        MecanumConfig config = PedroConfig.driveConfig();
        for (String name : new String[] {config.frontLeftName.get(), config.frontRightName.get(),
                config.backLeftName.get(), config.backRightName.get()}) {
            DcMotor motor = map.get(DcMotor.class, name);
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        pinpoint = map.get(GoBildaPinpointDriver.class, Constants.Drive.PINPOINT);
        localizer = new PinpointLocalizer(map, PedroConfig.pinpointConfig());
        Mecanum wheels = new Mecanum(map, config) {
            @Override
            public void applyDrive(DrivePowers powers) {
                // Follower reads the Pinpoint immediately before asking for wheel power.
                // Reject a bad sample here, before any output reaches the Hub.
                DrivePowers limited = limit(powers);
                if (limited == null) invalidPower = true;
                if (!active.getAsBoolean() || !isReady() || invalidPower) {
                    stop(true);
                    return;
                }
                super.applyDrive(limited);
            }
        };
        wheels.stop(true);
        follower = new Follower(localizer, wheels, new Foresight(routeConfig()));
        follower.holdEnd.set(false);
    }

    static ForesightConfig routeConfig() {
        ForesightConfig model = PedroConfig.foresightConfig();
        model.maxVelocityConstraint.set(MAX_SPEED_IN_S);
        return model;
    }

    /** The largest absolute mecanum wheel command is |forward| + |strafe| + |turn|. */
    static DrivePowers limit(DrivePowers input) {
        double peak = Math.abs(input.forward()) + Math.abs(input.strafe()) + Math.abs(input.turn());
        if (!Double.isFinite(peak)) return null;
        if (peak <= MAX_WHEEL_POWER) return input;
        double k = MAX_WHEEL_POWER / peak;
        return new DrivePowers(input.forward() * k, input.strafe() * k, input.turn() * k);
    }

    public void follow(Path path) {
        if (!isReady() || invalidPower) throw new IllegalStateException("Pedro drive unavailable");
        follower.follow(path);
    }

    /** Call once per control loop, including during INIT. */
    public void update() { follower.update(); }

    public void stop() {
        follower.stop();
        follower.drivetrain.stop(true);
    }

    public boolean idle() { return follower.idle(); }
    public boolean invalidPower() { return invalidPower; }
    public Pose pose() { return localizer.pose(); }

    public String status() {
        if (invalidPower) return "Invalid drive command";
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return pinpoint.getDeviceStatus().name();
        }
        return isReady() ? "READY" : "Invalid pose or velocity";
    }

    @Override public boolean isReady() {
        Pose p = pose();
        Velocity v = localizer.velocity();
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(p.x() + p.y() + p.heading() + v.vx + v.vy + v.omega);
    }

    // Preserve the existing millimeter/degree contract for Vision and Superstructure.
    @Override public double xMm() { return isReady() ? pose().x() * MM_PER_INCH : Double.NaN; }
    @Override public double yMm() { return isReady() ? pose().y() * MM_PER_INCH : Double.NaN; }
    @Override public double headingDeg() {
        return isReady() ? Math.IEEEremainder(Math.toDegrees(pose().heading()), 360) : Double.NaN;
    }
}
