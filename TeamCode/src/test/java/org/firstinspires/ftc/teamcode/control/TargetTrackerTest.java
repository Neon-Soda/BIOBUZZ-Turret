package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Vision.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.Constants;
import org.junit.Test;

public class TargetTrackerTest {
    private final TargetTracker tracker = new TargetTracker();

    // Project a known turret-frame point into the lens. Height is relative to the camera.
    private void sight(double id, double age, double forward, double left, double height) {
        double x = forward - CAMERA_FORWARD_MM, y = left - CAMERA_LEFT_MM;
        double yaw = Math.toRadians(YAW_DEG), pitch = Math.toRadians(PITCH_DEG);
        double roll = Math.toRadians(ROLL_DEG);
        double along = x * Math.cos(yaw) + y * Math.sin(yaw);
        double right = x * Math.sin(yaw) - y * Math.cos(yaw);
        double down = along * Math.sin(pitch) - height * Math.cos(pitch);
        tracker.observe(id, age, right * Math.cos(roll) + down * Math.sin(roll),
                down * Math.cos(roll) - right * Math.sin(roll),
                along * Math.cos(pitch) + height * Math.sin(pitch));
    }

    private void assertAim(double angle, double range) {
        TargetTracker.Aim aim = tracker.aim();
        assertNotNull(aim);
        assertEquals(angle + AIM_TRIM_DEG, aim.angleDeg, 1e-6);
        assertEquals(range, aim.rangeMm, 1e-6);
    }

    @Test public void tiltAndLensOffsetPreserveHorizontalRangeAndLeftRightSigns() {
        tracker.sample(0, 0, 0, 0, 0);
        double angle = Math.toDegrees(Math.atan2(300, 400));
        sight(1, 0, 400, -300, 100);
        assertAim(-angle, 500);
        sight(2, 0, 400, 300, 900);
        assertAim(angle, 500);
        assertEquals(CAMERA_HEIGHT_MM + 900, tracker.aim().heightMm, 1e-6);
        assertFalse(tracker.aim().stationary);
    }

    @Test public void cadOpticalAxisRotatesWithTheTurretAndHeightStaysAboveTheFloor() {
        // Independent STEP check. Extend the lens normal one metre, in the exported pose.
        tracker.sample(0, 0, 0, 0, -10.1048043);
        tracker.observe(1, 0, 0, 0, 1000);
        double left = -22.081465749 - 87.724638;
        double forward = 128.077793440 + 492.244236 - 4.173329836;
        assertEquals(Math.toDegrees(Math.atan2(left, forward)) + AIM_TRIM_DEG, tracker.aim().angleDeg, 0.001);
        assertEquals(Math.hypot(left, forward), tracker.aim().rangeMm, 0.001);
        assertEquals(328.214464661 + 866.025404 + 21.739311693, tracker.aim().heightMm, 0.001);
    }

    @Test public void clearingAfterRewindRejectsOldFramesAndAcceptsANewExposure() {
        tracker.sample(0, 0, 0, 0, -175);
        sight(1, 0, 1000, 0, 900);
        tracker.clear();
        tracker.sample(0.02, 0, 0, 0, -175);
        sight(1, 0, 1000, 0, 900);
        assertNull(tracker.aim());
        sight(2, 0.03, 1000, 0, 900);
        assertNull(tracker.aim());
        tracker.sample(0.06, 0, 0, 0, -175);
        sight(3, 0.02, 1000, 0, 900);
        assertAim(-175, 1000);
    }

    @Test public void interpolatesTurretAndTranslationAtExposureThenUsesLivePivot() {
        tracker.sample(0, 0, 0, 0, 10);
        tracker.sample(0.10, 80, 40, 0, 50);
        sight(1, 0.05, 1000, 0, 900);
        // The turret was at 30 degrees, then the robot moved another 40 mm forward and 20 left.
        double dx = 1000 * Math.cos(Math.toRadians(30)) - 40;
        double dy = 500 - 20;
        assertAim(Math.toDegrees(Math.atan2(dy, dx)), Math.hypot(dx, dy));
        assertFalse(tracker.aim().stationary);
    }

    @Test public void headingInterpolationAndSpeedCheckCrossTheWrapByTheShortArc() {
        tracker.sample(0, 0, 0, 179.75, 0);
        tracker.sample(0.10, 0, 0, -179.75, 0);
        sight(1, 0.05, 1000, 0, 900);
        // The target was straight ahead at 180 degrees. Re-express it at the new pivot.
        double turn = Math.toRadians(0.25);
        double dx = (1000 + PIVOT_FORWARD_MM) * Math.cos(turn) - PIVOT_FORWARD_MM;
        double dy = -(1000 + PIVOT_FORWARD_MM) * Math.sin(turn);
        assertAim(Math.toDegrees(Math.atan2(dy, dx)), Math.hypot(dx, dy));
        assertTrue(tracker.aim().stationary);
    }

    @Test public void duplicatePollNeverMovesTargetOrExtendsExposureLifetime() {
        tracker.sample(0, 0, 0, 0, 20);
        sight(7, 0, 1000, 0, 900);
        tracker.sample(MAX_AGE_S * 0.6, 0, 0, 0, -10);
        sight(7, 0, 1000, 0, 900);
        assertAim(20, 1000);
        tracker.sample(MAX_AGE_S * 1.2, 0, 0, 0, -15);
        sight(7, 0, 1000, 0, 900);
        assertNull(tracker.aim());
        sight(8, 0, 1000, 0, 900);
        assertAim(-15, 1000);
    }

    @Test public void droppedTrackingRequiresANewFrameAndContinuousPoseHistory() {
        tracker.sample(0, 0, 0, 0, 0);
        sight(1, 0, 1000, 0, 900);
        tracker.invalidate();
        assertNull(tracker.aim());
        sight(1, 0, 1000, 0, 900);
        assertNull(tracker.aim());
        sight(2, 0, 1000, 0, 900);
        assertNotNull(tracker.aim());
        tracker.sample(Constants.MAX_LOOP_GAP_S + 0.01, 0, 0, 0, 0);
        sight(3, 0.01, 1000, 0, 900);
        assertNull(tracker.aim());
        sight(4, 0, 1000, 0, 900);
        assertFalse(tracker.aim().stationary);
        tracker.sample(1, Double.NaN, 0, 0, 0);
        assertNull(tracker.aim());
    }

    @Test public void badFrameImmediatelyInvalidatesPriorSolution() {
        tracker.sample(0, 0, 0, 0, 0);
        tracker.observe(1, 0, 0, 0, 1000);
        assertNotNull(tracker.aim());
        tracker.observe(2, 0, 0, 0, -1);
        assertNull(tracker.aim());
        tracker.observe(3, 0, Double.NaN, 0, 1000);
        assertNull(tracker.aim());
        tracker.observe(4, -0.01, 0, 0, 1000);
        assertNull(tracker.aim());
    }
}
