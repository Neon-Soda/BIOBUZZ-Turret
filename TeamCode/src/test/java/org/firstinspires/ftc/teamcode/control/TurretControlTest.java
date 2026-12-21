package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Turret.*;
import static org.junit.Assert.*;

import org.junit.Test;

public class TurretControlTest {
    private static final TurretLimits ONE_TURN = new TurretLimits(-180, 180);
    private final TurretControl turret = new TurretControl(ONE_TURN);

    @Test public void requiresDirectedEncoderMotionAndNeutralSettling() {
        turret.update(0, 0, 0, 0);
        assertFalse(turret.atGoal(0, 0));
        turret.update(0.02, 0.02, 30, 0);
        assertEquals(1, turret.power(), 0);
        turret.update(0.04, 0.02, 30, 6);
        assertTrue(turret.motionVerified());
        turret.update(0.06, 0.02, 30, 14);
        assertEquals(0, turret.power(), 0);
        turret.update(0.08, 0.02, 30, 29);
        assertFalse(turret.atGoal(30, 29));
        turret.update(0.18, 0.10, 30, 29);
        assertTrue(turret.atGoal(30, 29));
        assertFalse(turret.atGoal(30, 25));
        assertFalse(turret.atGoal(ONE_TURN.maxDeg + 1, ONE_TURN.maxDeg));
    }

    @Test public void fineMoveUsesIsolatedPulsesAndCancelsAtCurrentAngle() {
        turret.update(0, 0, -12, 0);
        assertEquals(-1, turret.power(), 0);
        turret.update(PULSE_S, PULSE_S, -12, -4);
        assertEquals(0, turret.power(), 0);
        turret.update(0.05, 0.03, -12, -5);
        assertEquals(0, turret.power(), 0);
        turret.update(0.12, 0.07, -12, -5);
        assertEquals(-1, turret.power(), 0);
        turret.update(0.13, 0.01, -6, -6);
        assertEquals(0, turret.power(), 0);
        assertFalse(turret.fault());
    }

    @Test public void rewindTakesTheLongWayAndNeverDrivesOutwardAtAStop() {
        turret.update(0, 0, ONE_TURN.minDeg + 1, ONE_TURN.maxDeg);
        assertEquals(-1, turret.power(), 0);
        TurretControl reverse = new TurretControl(ONE_TURN);
        reverse.update(0, 0, ONE_TURN.maxDeg - 1, ONE_TURN.minDeg);
        assertEquals(1, reverse.power(), 0);
        reverse.update(0.02, 0.02, ONE_TURN.minDeg, ONE_TURN.minDeg);
        assertEquals(0, reverse.power(), 0);
    }

    @Test public void missingEncoderTripsEvenBetweenFinePulses() {
        for (double goal : new double[] {10, -90}) {
            TurretControl drive = new TurretControl(ONE_TURN);
            for (int i = 0; i < 24; i++) drive.update(i * 0.02, 0.02, goal, 0);
            assertTrue(drive.fault());
            assertEquals(0, drive.power(), 0);
            drive.update(0.5, 0.02, 0, 0);
            assertTrue(drive.fault());
            assertFalse(drive.atGoal(0, 0));
        }
    }

    @Test public void wrongDirectionFaultsAndStopsBothCommands() {
        turret.update(0, 0, -60, 0);
        turret.update(0.02, 0.02, -60, 4);
        assertTrue(turret.fault());
        assertEquals(0, turret.power(), 0);
        assertFalse(turret.motionVerified());
    }

    @Test public void invalidFeedbackAndOvertravelFaultImmediately() {
        for (double angle : new double[] {ONE_TURN.minDeg - OVERTRAVEL_DEG - 1,
                ONE_TURN.maxDeg + OVERTRAVEL_DEG + 1, Double.NaN}) {
            TurretControl drive = new TurretControl(ONE_TURN);
            drive.update(0, 0.02, 0, angle);
            assertTrue(drive.fault());
            assertEquals(0, drive.power(), 0);
        }
    }

    @Test public void implausibleCountJumpCannotSendTheTurretBackAcrossTheRobot() {
        turret.update(0, 0, 114, 114);
        turret.update(0.02, 0.02, 114, 0);
        assertTrue(turret.fault());
        assertEquals(0, turret.power(), 0);
    }
}
