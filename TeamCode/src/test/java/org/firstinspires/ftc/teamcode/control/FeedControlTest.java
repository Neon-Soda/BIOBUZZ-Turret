package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;
import static org.firstinspires.ftc.teamcode.control.FeedControl.State.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.Constants;
import org.junit.Test;

public class FeedControlTest {
    private static final double EPSILON_S = 0.001;
    private final FeedControl gate = new FeedControl();
    private double now;

    private boolean step(double seconds, boolean requested, boolean ready) {
        now += seconds;
        return gate.update(now, requested, ready);
    }

    // Keep the simulated loop running throughout a dwell, including recovery.
    private void hold(double seconds, boolean requested, boolean ready, boolean open) {
        int steps = (int) Math.ceil(seconds / 0.02);
        for (int i = 0; i < steps; i++) {
            assertEquals(open, step(seconds / steps, requested, ready));
        }
    }

    private void qualifyAndOpen() {
        assertFalse(step(0, true, true));
        assertEquals(QUALIFYING, gate.state());
        hold(READY_TIME_S - EPSILON_S, true, true, false);
        assertTrue(step(2 * EPSILON_S, true, true));
        assertEquals(FEEDING, gate.state());
    }

    @Test public void continuousRequestRequiresRecoveryAndFreshQualificationBetweenPulses() {
        qualifyAndOpen();
        hold(GATE_PULSE_S - EPSILON_S, true, true, true);
        assertFalse(step(2 * EPSILON_S, true, true));
        assertEquals(RECOVERING, gate.state());
        hold(RECOVER_S - EPSILON_S, true, true, false);
        assertEquals(RECOVERING, gate.state());
        assertFalse(step(2 * EPSILON_S, true, true));
        qualifyAndOpen();
    }

    @Test public void interruptedReadinessOrRequestCannotCountTowardQualification() {
        hold(READY_TIME_S, false, true, false);
        hold(READY_TIME_S, true, false, false);
        hold(READY_TIME_S - EPSILON_S, true, true, false);
        assertFalse(step(0.01, true, false));
        assertEquals(CLOSED, gate.state());
        hold(READY_TIME_S - EPSILON_S, true, true, false);
        assertFalse(step(0.01, false, true));
        assertEquals(CLOSED, gate.state());
        qualifyAndOpen();
    }

    @Test public void releaseMidPulseClosesImmediatelyAndQuickRepressCannotReopen() {
        qualifyAndOpen();
        assertFalse(step(0.01, false, true));
        assertEquals(RECOVERING, gate.state());
        hold(RECOVER_S - EPSILON_S, true, true, false);
        assertEquals(RECOVERING, gate.state());
        assertFalse(step(2 * EPSILON_S, true, true));
        qualifyAndOpen();
    }

    @Test public void losingReadinessClosesImmediatelyAndReleaseDoesNotCancelRecovery() {
        qualifyAndOpen();
        assertFalse(step(0.01, true, false));
        assertEquals(RECOVERING, gate.state());
        hold(RECOVER_S / 2, false, false, false);
        assertEquals(RECOVERING, gate.state());
        hold(RECOVER_S / 2 - EPSILON_S, true, true, false);
        assertEquals(RECOVERING, gate.state());
        assertFalse(step(2 * EPSILON_S, true, true));
        qualifyAndOpen();
    }

    @Test public void loopGapClockRollbackAndInvalidTimeCannotLeaveGateOpen() {
        qualifyAndOpen();
        assertFalse(step(Constants.MAX_LOOP_GAP_S + 0.01, true, true));
        qualifyAndOpen();
        assertFalse(step(-0.01, true, true));
        qualifyAndOpen();
        assertFalse(gate.update(Double.NaN, true, true));
        assertEquals(CLOSED, gate.state());
    }
}
