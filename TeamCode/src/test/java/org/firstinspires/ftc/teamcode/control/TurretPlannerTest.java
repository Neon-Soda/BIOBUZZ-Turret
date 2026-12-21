package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;
import static org.firstinspires.ftc.teamcode.Constants.Turret.*;
import static org.firstinspires.ftc.teamcode.control.TurretPlanner.State.*;
import static org.junit.Assert.*;

public class TurretPlannerTest {
    private static final TurretLimits ONE_TURN = new TurretLimits(-180, 180);
    private final TurretPlanner planner = new TurretPlanner(ONE_TURN);

    @Test public void equivalentAnglesRespectAsymmetricLimitsAndThePreviousTurn() {
        TurretLimits frc = new TurretLimits(-270, 80);
        assertEquals(-260, frc.resolve(100, 75), 0);
        assertEquals(-270, frc.resolve(90, 80), 0);
        assertEquals(80, frc.resolve(-280, -100), 0);
        assertTrue(Double.isNaN(frc.resolve(85, 0)));
        assertTrue(Double.isNaN(frc.resolve(Double.NaN, 0)));
        TurretLimits overlap = new TurretLimits(-200, 200);
        assertEquals(181, overlap.resolve(-179, 178), 0);
        assertEquals(-181, overlap.resolve(179, -178), 0);
        assertEquals(180, overlap.resolve(-180, 176), 0);
        assertEquals(-180, overlap.resolve(180, -176), 0);
    }

    @Test public void oneTurnCoversEveryBearingEvenIfZeroIsNotCentered() {
        for (double low : new double[] {-180, -270, -65}) {
            TurretLimits limits = new TurretLimits(low, low + 360);
            for (int i = -2880; i <= 2880; i++) {
                double bearing = i * 0.25;
                double resolved = limits.resolve(bearing, low + 12);
                assertTrue(limits.contains(resolved));
                assertEquals(0, Math.IEEEremainder(resolved - bearing, 360), 1e-8);
            }
        }
    }

    private void track(double t, double angle, boolean settled, double bearing) {
        planner.update(t, angle, settled, true, false, true, bearing, 0);
    }

    private double startRewind() {
        track(0, 178, true, 178);
        track(0.02, 178, true, -178);
        assertEquals(CONFIRM_WRAP, planner.state());
        assertEquals(178, planner.goal(), 0);
        double start = 0.03 + WRAP_CONFIRM_S;
        track(start, 178, true, -178);
        assertEquals(WRAPPING, planner.state());
        assertEquals(-178, planner.goal(), 0);
        return start;
    }

    @Test public void noiseDoesNotCommitALongSweep() {
        track(0, 179, true, -179);
        track(WRAP_CONFIRM_S / 2, 179, true, 179);
        assertEquals(TRACK, planner.state());
        assertEquals(179, planner.goal(), 0);
        track(0.20, 179, true, -179);
        track(0.21, 179, true, Double.NaN);
        assertEquals(HOLD, planner.state());
        assertEquals(179, planner.goal(), 0);
    }

    @Test public void rewindSurvivesLostVisionAndRequiresReacquisition() {
        startRewind();
        track(0.5, 60, false, Double.NaN);
        assertEquals(WRAPPING, planner.state());
        assertEquals(-178, planner.goal(), 0);
        track(1.0, -100, false, 170);
        assertEquals(-178, planner.goal(), 0);
        track(1.4, -178, true, -177);
        assertEquals(REACQUIRE, planner.state());
        track(1.42, -178, true, Double.NaN);
        assertEquals(HOLD, planner.state());
        track(1.5, -178, true, -175);
        assertEquals(TRACK, planner.state());
        assertEquals(-175, planner.goal(), 0);
    }

    @Test public void releaseTargetChangeAndPoseLossCancelRewind() {
        for (int i = 0; i < 3; i++) {
            startRewind();
            planner.update(0.3, 118, false, i != 0, i == 1, i != 2, Double.NaN, 0);
            assertEquals(HOLD, planner.state());
            assertEquals(118, planner.goal(), 0);
        }
    }

    @Test public void manualJogClampsAtTheConfiguredStops() {
        TurretPlanner actual = new TurretPlanner();
        actual.update(0, 0, false, false, false, false, Double.NaN, POSITIVE_LIMIT_DEG + 10);
        assertEquals(POSITIVE_LIMIT_DEG, actual.goal(), 0);
        actual.update(0.02, 0, false, false, false, false, Double.NaN,
                NEGATIVE_LIMIT_DEG - POSITIVE_LIMIT_DEG - 10);
        assertEquals(NEGATIVE_LIMIT_DEG, actual.goal(), 0);
    }

    @Test public void timeoutStartsWhenTheRewindIsCommitted() {
        double deadline = startRewind() + WRAP_TIMEOUT_S;
        track(deadline - 0.01, -30, false, Double.NaN);
        assertEquals(WRAPPING, planner.state());
        track(deadline + 0.01, -30, false, Double.NaN);
        assertEquals(TIMED_OUT, planner.state());
    }

    @Test public void encoderFeedbackCompletesBothRewindsWithNoVisionDuringTheSweep() {
        for (int sign : new int[] {-1, 1}) {
            for (double rpm : new double[] {45, 65, 89}) simulateRewind(sign, rpm);
        }
    }

    // Illustrative loaded CR model with faster braking than acceleration. No field calibration.
    private void simulateRewind(int sign, double rpm) {
        TurretPlanner plan = new TurretPlanner(ONE_TURN);
        TurretControl control = new TurretControl(ONE_TURN);
        double dt = 0.02, angle = sign * 179, velocity = 0, target = -angle;
        boolean sawWrap = false, cleared = false, crossedCenter = false;
        for (int tick = 0; tick < 300; tick++) {
            double now = tick * dt;
            double measured = Math.rint(angle * TICKS_PER_TURN / 360) * 360 / TICKS_PER_TURN;
            double bearing = sawWrap && !cleared ? Double.NaN : target;
            plan.update(now, measured, control.atGoal(plan.goal(), measured), true, tick == 0,
                    true, bearing, 0);
            control.update(now, dt, plan.goal(), measured);
            assertFalse(control.faultReason(), control.fault());
            assertNotEquals(TIMED_OUT, plan.state());
            assertTrue(Math.abs(angle) <= 180);
            if (plan.state() == WRAPPING) sawWrap = true;
            if (Math.abs(angle) < 10) crossedCenter = true;
            if (plan.state() == REACQUIRE) {
                assertTrue(crossedCenter);
                assertEquals(0, control.power(), 0);
                cleared = true;
            }
            if (plan.state() == TRACK) {
                assertTrue(cleared && sawWrap);
                assertTrue(control.atGoal(target, measured));
                return;
            }
            double demand = control.power() * rpm * 6;
            double tau = demand == 0 ? 0.02 : 0.10;
            double nextVelocity = demand + (velocity - demand) * Math.exp(-dt / tau);
            angle += demand * dt + tau * (velocity - nextVelocity);
            velocity = nextVelocity;
        }
        fail("No reacquisition at " + rpm + " RPM");
    }
}
