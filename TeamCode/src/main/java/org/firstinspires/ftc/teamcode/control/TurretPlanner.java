package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Turret.*;

/** Selects continuous turret angles and commits a cable-safe rewind across the travel seam. */
public final class TurretPlanner {
    public enum State { HOLD, TRACK, CONFIRM_WRAP, WRAPPING, REACQUIRE, TIMED_OUT }

    private final TurretLimits limits;
    private State state = State.HOLD;
    private double goal, since;

    public TurretPlanner() { this(TurretLimits.LIMITS); }
    TurretPlanner(TurretLimits limits) { this.limits = limits; }

    /** Pass NaN for a missing target. A rewind can outlive the image, never the tracking request. */
    public void update(double now, double measured, boolean atGoal, boolean auto, boolean changed,
                       boolean poseValid, double bearing, double jogDelta) {
        if (state == State.TIMED_OUT) return;
        if (changed || !auto || !poseValid) {
            if (state != State.HOLD || auto) goal = limits.clamp(measured);
            state = State.HOLD;
            if (!auto) goal = limits.clamp(goal + jogDelta);
            if (!auto || !poseValid) return;
        }

        if (state == State.WRAPPING) {
            if (now - since >= WRAP_TIMEOUT_S) state = State.TIMED_OUT;
            else if (atGoal) state = State.REACQUIRE;
            return;
        }

        double solution = limits.resolve(bearing, state == State.TRACK ? goal : measured);
        if (!Double.isFinite(solution)) {
            if (state != State.HOLD) goal = limits.clamp(measured);
            state = State.HOLD;
            return;
        }

        // A noisy tag at the seam must persist on the far side before committing a long move.
        if (Math.abs(solution - measured) > 180.0) {
            if (state != State.CONFIRM_WRAP) {
                state = State.CONFIRM_WRAP;
                goal = limits.clamp(measured);
                since = now;
            } else if (now - since >= WRAP_CONFIRM_S) {
                state = State.WRAPPING;
                goal = solution;
                since = now;
            }
            return;
        }
        state = State.TRACK;
        goal = solution;
    }

    public double goal() { return goal; }
    public State state() { return state; }
}
