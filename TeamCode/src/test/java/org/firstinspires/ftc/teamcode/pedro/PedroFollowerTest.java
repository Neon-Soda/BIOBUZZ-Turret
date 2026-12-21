package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;

import org.junit.Test;

import java.util.Collections;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Replay known odometry through the real follower without hardware or a wall clock. */
public class PedroFollowerTest {
    @Test public void straightDrivesForwardThenStops() {
        replay(PedroRoute.STRAIGHT, 0);
    }

    @Test public void curveDrivesLeftAndReturnsToCenterThenStops() {
        replay(PedroRoute.CURVE, CURVE_OFFSET_IN);
    }

    private static void replay(PedroRoute route, double peakLeft) {
        Path path = route.path();
        checkPose(path.get(0), 0, 0);
        checkPose(path.get(0.5), LENGTH_IN / 2, peakLeft);
        checkPose(path.endPose(), LENGTH_IN, 0);

        ReplayLocalizer localizer = new ReplayLocalizer();
        RecordingDrive drive = new RecordingDrive();
        Follower follower = new Follower(localizer, drive, new Foresight(PedroDrive.routeConfig()));
        follower.holdEnd.set(false);
        follower.follow(path);
        assertTrue(follower.following());

        // Two seconds of samples, in inches and inches per second. Both routes keep zero yaw.
        double dt = 0.02;
        for (int i = 0; i <= 100; i++) {
            double t = i / 100.0;
            Pose pose = new Pose(LENGTH_IN * t, 4 * peakLeft * t * (1 - t), 0);
            Velocity velocity = i == 0 || i == 100 ? Velocity.zero()
                    : new Velocity(LENGTH_IN / 2, 2 * peakLeft * (1 - 2 * t), 0);
            localizer.sample = MotionState.ofVelocity(pose, velocity);
            follower.update(dt);
            assertTrue(PedroDrive.limit(drive.last) != null);
            if (i == 0) {
                assertTrue(drive.last.forward() > 0);
                if (peakLeft > 0) assertTrue(drive.last.strafe() > 0);
                else assertEquals(0, drive.last.strafe(), 1e-9);
            }
            if (i == 50) assertTrue(follower.following());
        }

        // Pedro transitions to IDLE after exhausting the path, then issues a drivetrain stop.
        follower.update(dt);
        assertTrue(follower.idle());
        assertFalse(follower.isBusy());
        follower.update(dt);
        assertTrue(drive.stopped);
        assertEquals(0, drive.last.forward(), 0);
        assertEquals(0, drive.last.strafe(), 0);
        assertEquals(0, drive.last.turn(), 0);
    }

    private static void checkPose(Pose pose, double forward, double left) {
        assertEquals(forward, pose.x(), 1e-8);
        assertEquals(left, pose.y(), 1e-8);
        assertEquals(0, pose.heading(), 1e-8);
    }

    private static final class ReplayLocalizer implements Localizer {
        MotionState sample = MotionState.zero();
        @Override public void setPose(Pose pose) { sample = sample.withPose(pose); }
        @Override public MotionState state() { return sample; }
        @Override public void update() {}
        @Override public void reset() { sample = MotionState.zero(); }
    }

    private static final class RecordingDrive implements Drivetrain {
        DrivePowers last = DrivePowers.zero();
        boolean stopped;

        @Override public void drive(DrivePowers powers, boolean manual) {
            assertFalse(manual);
            assertTrue(Double.isFinite(powers.forward()));
            assertTrue(Double.isFinite(powers.strafe()));
            assertTrue(Double.isFinite(powers.turn()));
            last = powers;
            stopped = false;
        }

        @Override public void stop() { last = DrivePowers.zero(); stopped = true; }
        @Override public void stop(boolean brake) { stop(); }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
        @Override public double maxScaling(DrivePowers current, DrivePowers delta) { return 1; }
        @Override public double interpolateVelocity(double x, double y, double theta) {
            return 1 / (Math.abs(Math.cos(theta)) / x + Math.abs(Math.sin(theta)) / y);
        }
    }
}
