package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;
import org.firstinspires.ftc.teamcode.Constants;

/** A gate pulse always requires a live request and continued readiness. */
public final class FeedControl {
    public enum State { CLOSED, QUALIFYING, FEEDING, RECOVERING }
    private State state = State.CLOSED;
    private double since, lastUpdate = Double.NaN;

    private void reset() { state = State.CLOSED; }
    public State state() { return state; }

    public boolean update(double now, boolean requested, boolean ready) {
        if (!Double.isFinite(now) || now < lastUpdate || now - lastUpdate > Constants.MAX_LOOP_GAP_S) reset();
        lastUpdate = now;
        if (!Double.isFinite(now)) return false;
        if (state == State.FEEDING) {
            if (!requested || !ready || now - since >= GATE_PULSE_S) {
                state = State.RECOVERING;
                since = now;
            }
        } else if (state == State.RECOVERING) {
            if (now - since >= RECOVER_S) reset();
        } else if (!requested || !ready) {
            reset();
        } else if (state == State.CLOSED) {
            state = State.QUALIFYING;
            since = now;
        } else if (now - since >= READY_TIME_S) {
            state = State.FEEDING;
            since = now;
        }
        return state == State.FEEDING;
    }
}
