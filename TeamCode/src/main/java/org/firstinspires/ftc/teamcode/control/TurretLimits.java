package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Turret.*;
import static org.firstinspires.ftc.teamcode.control.ShotCalculator.clip;

/** Physical angles are continuous from the forward index. Only target bearings can wrap. */
public final class TurretLimits {
    public static final TurretLimits LIMITS = new TurretLimits(NEGATIVE_LIMIT_DEG, POSITIVE_LIMIT_DEG);
    public final double minDeg, maxDeg;

    TurretLimits(double minDeg, double maxDeg) {
        this.minDeg = minDeg;
        this.maxDeg = maxDeg;
    }

    public boolean contains(double angle) {
        return Double.isFinite(minDeg) && Double.isFinite(maxDeg) && angle >= minDeg && angle <= maxDeg;
    }

    public double clamp(double angle) {
        return clip(angle, minDeg, maxDeg);
    }

    /** Nearest legal bearing + 360*k. An unreachable bearing must never qualify a shot. */
    public double resolve(double bearing, double reference) {
        if (!contains(0) || !Double.isFinite(bearing) || !Double.isFinite(reference)) {
            return Double.NaN;
        }
        double angle = Math.IEEEremainder(bearing, 360.0);
        double first = Math.ceil((minDeg - angle) / 360.0);
        double last = Math.floor((maxDeg - angle) / 360.0);
        if (first > last) return Double.NaN;

        double nearest = Math.round((reference - angle) / 360.0);
        return angle + 360.0 * clip(nearest, first, last);
    }
}
