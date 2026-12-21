package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Constants;

import static org.firstinspires.ftc.teamcode.Constants.Turret.*;

/** Through Bore position loop for two linked, full-speed continuous rotation servos. */
public final class TurretControl {
    private final TurretLimits limits;
    private double power, previousAngle = Double.NaN;
    private double started, stopped = Double.NEGATIVE_INFINITY;
    private double direction, progressAngle, progressTime, startAngle;
    private int reversals;
    private boolean moved, settled;
    private String fault;

    public TurretControl() { this(TurretLimits.LIMITS); }
    TurretControl(TurretLimits limits) { this.limits = limits; }

    private void fail(String message) {
        fault = message;
        power = 0;
        settled = false;
    }

    private void neutral(double now) {
        if (power != 0) stopped = now;
        power = 0;
    }

    public void update(double now, double dt, double goal, double measured) {
        if (fault()) return;
        if (!limits.contains(0) || !limits.contains(goal) || Math.abs(SIGN_A) != 1 || Math.abs(SIGN_B) != 1
                || !Double.isFinite(now + dt + measured) || dt < 0 || dt > Constants.MAX_LOOP_GAP_S
                || measured < limits.minDeg - OVERTRAVEL_DEG || measured > limits.maxDeg + OVERTRAVEL_DEG) {
            fail("Turret limit, configuration or feedback error");
            return;
        }

        if (Double.isFinite(previousAngle) && Math.abs(measured - previousAngle)
                > PROOF_MOTION_DEG + MAX_FEEDBACK_DEG_PER_S * dt) {
            fail("Turret encoder jumped. Check Through Bore");
            return;
        }
        double speed = Double.isFinite(previousAngle) && dt > 0 ? (measured - previousAngle) / dt : 0;
        previousAngle = measured;
        // This error must stay unwrapped. The short arc can cross a cable stop.
        double error = goal - measured;
        double distance = Math.abs(error);
        double requested = Math.signum(error);
        settled = false;

        // Keep checking for progress during the neutral intervals between short pulses.
        if (direction != 0) {
            double progress = (measured - progressAngle) * direction;
            if (progress < -PROOF_MOTION_DEG) {
                fail("Turret moved backwards. Check encoder and servo directions");
                return;
            }
            if (progress >= PROGRESS_DEG) {
                progressAngle = measured;
                progressTime = now;
            }
            if ((measured - startAngle) * direction >= PROOF_MOTION_DEG) moved = true;
            if (distance > TOLERANCE_DEG && requested == direction && now - progressTime > STALL_S) {
                fail("Turret stalled. Check Through Bore and drive");
                return;
            }
        }

        if (distance <= TOLERANCE_DEG && limits.contains(measured)) {
            neutral(now);
            settled = now - stopped >= SETTLE_S && Math.abs(speed) <= SETTLED_DEG_PER_S;
            if (settled) {
                direction = 0;
                reversals = 0;
            }
            return;
        }

        // Stop before coasting through the target. Approach the last few degrees in bursts.
        if (power != 0) {
            double lead = Math.max(0, speed * power) * BRAKE_LEAD_S;
            if (requested != power || distance <= lead + TOLERANCE_DEG
                    || (distance <= FINE_ZONE_DEG && now - started >= PULSE_S - 1e-6)) {
                neutral(now);
            }
            return;
        }
        if (now - stopped < SETTLE_S) return;

        if (direction != requested) {
            if (direction != 0 && ++reversals > MAX_CORRECTION_REVERSALS) {
                fail("Turret did not settle. Check pulse timing and drivetrain");
                return;
            }
            direction = requested;
            startAngle = progressAngle = measured;
            progressTime = now;
        }
        started = now;
        power = requested;
    }

    public boolean atGoal(double goal, double measured) {
        return !fault() && moved && settled && limits.contains(goal) && limits.contains(measured)
                && Math.abs(goal - measured) <= TOLERANCE_DEG;
    }

    public double power() { return power; }
    public boolean motionVerified() { return moved; }
    public boolean fault() { return fault != null; }
    public String faultReason() { return fault; }
}
