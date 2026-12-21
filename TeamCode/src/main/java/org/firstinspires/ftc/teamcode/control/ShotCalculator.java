package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Constants.Shooter;

/** Interpolates one pair of flywheel and hood commands per shot. Never extrapolates. */
public final class ShotCalculator {
    private ShotCalculator() {}

    // TODO(robot) Replace every row with measured {horizontal range from pivot in mm, wheel RPM, hood}.
    // Test a stationary shot at each row and halfway between rows. Remove untested distances.
    static final double[][] SHOTS = {
        { 350, 1500, 0.43 },
        { 650, 1800, 0.47 },
        { 950, 2100, 0.51 },
        {1300, 2400, 0.55 },
        {1650, 2700, 0.59 }
    };

    public static final class Shot {
        public final double rpm, hood;

        public Shot(double rpm, double hood) {
            this.rpm = rpm;
            this.hood = hood;
        }

        public boolean valid() {
            return rpm > 0 && rpm <= Shooter.MAX_RPM
                    && hood >= Shooter.HOOD_MIN && hood <= Shooter.HOOD_MAX;
        }
    }

    public static Shot forRange(double rangeMm) {
        if (!Double.isFinite(rangeMm) || rangeMm < SHOTS[0][0]) return null;
        for (int i = 1; i < SHOTS.length; i++) {
            double[] a = SHOTS[i - 1], b = SHOTS[i];
            if (rangeMm <= b[0]) {
                double t = (rangeMm - a[0]) / (b[0] - a[0]);
                Shot result = new Shot(a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]));
                return result.valid() ? result : null;
            }
        }
        return null;
    }

    public static double ticksPerSecond(double outputRpm, double reduction) {
        return outputRpm * reduction * Constants.MOTOR_TICKS_PER_REV / 60.0;
    }

    public static double wheelRpm(double ticksPerSecond) {
        return ticksPerSecond / ticksPerSecond(1.0, Shooter.MOTOR_TURNS_PER_WHEEL);
    }

    public static double turretDegrees(int deltaTicks) {
        return deltaTicks * 360.0 * Constants.Turret.ENCODER_SIGN / Constants.Turret.TICKS_PER_TURN;
    }

    public static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
