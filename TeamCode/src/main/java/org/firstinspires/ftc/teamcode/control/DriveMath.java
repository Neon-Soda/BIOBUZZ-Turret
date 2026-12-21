package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Constants.Drive;

/** Planar coordinates are forward, left and counterclockwise. */
public final class DriveMath {
    private DriveMath() {}

    /** Returns front left, front right, back left, back right. Use zero heading for robot inputs. */
    public static double[] wheelPowers(double forward, double left, double ccw,
                                      double headingDeg, double scale) {
        double angle = Math.toRadians(headingDeg);
        double x = forward * Math.cos(angle) + left * Math.sin(angle);
        double y = left * Math.cos(angle) - forward * Math.sin(angle);
        double sum = Math.abs(x) + Math.abs(y) + Math.abs(ccw);
        if (!Double.isFinite(sum) || !Double.isFinite(scale)) {
            return new double[4];
        }
        double k = Math.max(0, Math.min(1, scale)) / Math.max(1, sum);
        return new double[] {
                (x - y - ccw) * k, (x + y + ccw) * k,
                (x + y - ccw) * k, (x - y + ccw) * k
        };
    }

    /** Tracks forward travel in the frame at START, including when the robot was turned during INIT. */
    public static final class StraightRun {
        private final double startX, startY, startHeading, cos, sin;
        private double progressMm, progressTime;
        private double forwardMm, lateralMm, headingError;

        public StraightRun(double xMm, double yMm, double headingDeg) {
            startX = xMm;
            startY = yMm;
            startHeading = headingDeg;
            cos = Math.cos(Math.toRadians(headingDeg));
            sin = Math.sin(Math.toRadians(headingDeg));
        }

        /** A non-null result ends the run. Never reverse to correct an overshoot. */
        public String stopReason(double xMm, double yMm, double headingDeg, double elapsedS) {
            double dx = xMm - startX;
            double dy = yMm - startY;
            forwardMm = dx * cos + dy * sin;
            lateralMm = dy * cos - dx * sin;
            headingError = Math.IEEEremainder(startHeading - headingDeg, 360);
            if (!Double.isFinite(forwardMm) || !Double.isFinite(lateralMm)
                    || !Double.isFinite(headingError)) return "Invalid pose";
            if (elapsedS >= Drive.AUTO_TIMEOUT_S) return "Timeout";
            if (Math.abs(lateralMm) >= Drive.AUTO_LATERAL_LIMIT_MM) return "Lateral limit";
            if (Math.abs(headingError) >= Drive.AUTO_HEADING_LIMIT_DEG) return "Heading limit";
            if (forwardMm < -Drive.AUTO_TOLERANCE_MM) return "Wrong travel direction";
            if (forwardMm > Drive.AUTO_DISTANCE_MM + Drive.AUTO_TOLERANCE_MM) return "Overshoot";
            if (forwardMm >= Drive.AUTO_DISTANCE_MM - Drive.AUTO_TOLERANCE_MM) return "Complete";
            if (forwardMm - progressMm >= Drive.AUTO_TOLERANCE_MM) {
                progressTime = elapsedS;
                progressMm = forwardMm;
            }
            return elapsedS - progressTime >= Drive.AUTO_STALL_S ? "No progress" : null;
        }

        public double forwardInput() {
            return Math.min(1, (Drive.AUTO_DISTANCE_MM - forwardMm) * Drive.AUTO_KP / Drive.AUTO_MAX_POWER);
        }

        public double turnInput() {
            return Math.max(-1, Math.min(1, headingError * Drive.AUTO_HEADING_KP / Drive.AUTO_MAX_POWER));
        }
    }
}
