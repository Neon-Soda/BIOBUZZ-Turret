package org.firstinspires.ftc.teamcode.control;

import java.util.ArrayDeque;
import org.firstinspires.ftc.teamcode.Constants;
import static org.firstinspires.ftc.teamcode.Constants.Vision.*;

/** Converts a rotating camera's observation into a fixed field point for one short-lived frame. */
public final class TargetTracker {
    public enum Cell {
        RED_FAR(30), RED_AUDIENCE(34), BLUE_AUDIENCE(38), BLUE_FAR(42);
        public final int firstId;
        Cell(int firstId) { this.firstId = firstId; }
    }

    public static final class Aim {
        public final double angleDeg, rangeMm, heightMm;
        public final boolean stationary;

        Aim(double angleDeg, double rangeMm, double heightMm, boolean stationary) {
            this.angleDeg = angleDeg;
            this.rangeMm = rangeMm;
            this.heightMm = heightMm;
            this.stationary = stationary;
        }
    }

    private static final class Sample {
        final double time, x, y, yaw, turret;
        Sample(double time, double x, double y, double yaw, double turret) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.yaw = yaw;
            this.turret = turret;
        }

        double pivotX() {
            double h = Math.toRadians(yaw);
            return x + PIVOT_FORWARD_MM * Math.cos(h) - PIVOT_LEFT_MM * Math.sin(h);
        }

        double pivotY() {
            double h = Math.toRadians(yaw);
            return y + PIVOT_FORWARD_MM * Math.sin(h) + PIVOT_LEFT_MM * Math.cos(h);
        }
    }

    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private double fieldX, fieldY, fieldHeight, lastFrame = Double.NaN;
    private double capture = Double.NEGATIVE_INFINITY;

    public void clear() {
        history.clear();
        invalidate();
    }

    public void invalidate() {
        capture = Double.NEGATIVE_INFINITY;
    }

    public void sample(double now, double x, double y, double yaw, double turret) {
        if (!Double.isFinite(now + x + y + yaw + turret)) {
            clear();
            return;
        }
        if (!history.isEmpty() && (now <= history.getLast().time
                || now - history.getLast().time > Constants.MAX_LOOP_GAP_S)) clear();
        history.addLast(new Sample(now, x, y, yaw, turret));
        while (now - history.getFirst().time > MAX_AGE_S + Constants.MAX_LOOP_GAP_S) {
            history.removeFirst();
        }
    }

    private Sample at(double time) {
        Sample a = null;
        for (Sample b : history) {
            if (b.time == time) return b;
            if (b.time > time) {
                if (a == null) return null;
                double t = (time - a.time) / (b.time - a.time);
                return new Sample(time, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
                        a.yaw + t * Math.IEEEremainder(b.yaw - a.yaw, 360),
                        a.turret + t * (b.turret - a.turret));
            }
            a = b;
        }
        return null;
    }

    /** Limelight camera-space axes are right, down, forward. Input distances are in mm. */
    public void observe(double frameId, double ageS, double right, double down, double forward) {
        if (history.isEmpty() || !Double.isFinite(frameId + ageS + right + down + forward)
                || ageS < 0 || ageS > MAX_AGE_S || forward <= 0) {
            invalidate();
            return;
        }
        // Repeated USB polls can return one image with a new Control Hub receipt timestamp.
        if (frameId == lastFrame) return;
        lastFrame = frameId;
        invalidate();
        double time = history.getLast().time - ageS;
        Sample pose = at(time);
        if (pose == null) return;

        double roll = Math.toRadians(ROLL_DEG), pitch = Math.toRadians(PITCH_DEG);
        double levelLeft = -right * Math.cos(roll) + down * Math.sin(roll);
        double levelDown = right * Math.sin(roll) + down * Math.cos(roll);
        double levelForward = forward * Math.cos(pitch) + levelDown * Math.sin(pitch);
        // Report target height for checking the mount. The shot table uses horizontal range.
        fieldHeight = CAMERA_HEIGHT_MM + forward * Math.sin(pitch) - levelDown * Math.cos(pitch);
        double yaw = Math.toRadians(YAW_DEG);
        double x = CAMERA_FORWARD_MM + levelForward * Math.cos(yaw) - levelLeft * Math.sin(yaw);
        double y = CAMERA_LEFT_MM + levelForward * Math.sin(yaw) + levelLeft * Math.cos(yaw);
        double heading = Math.toRadians(pose.yaw + pose.turret);
        fieldX = pose.pivotX() + x * Math.cos(heading) - y * Math.sin(heading);
        fieldY = pose.pivotY() + x * Math.sin(heading) + y * Math.cos(heading);
        capture = time;
    }

    public Aim aim() {
        Sample live = history.peekLast();
        if (live == null || live.time - capture > MAX_AGE_S) return null;
        double dx = fieldX - live.pivotX(), dy = fieldY - live.pivotY();
        double bearing = Math.toDegrees(Math.atan2(dy, dx)) - live.yaw + AIM_TRIM_DEG;
        // TODO(robot) Check the 100 ms stationarity window during braking. Keep both speed checks in sync.
        Sample past = at(live.time - 0.10);
        boolean stationary = past != null
                && Math.hypot(live.x - past.x, live.y - past.y) <= MAX_SHOT_SPEED_MM_S * 0.10
                && Math.abs(Math.IEEEremainder(live.yaw - past.yaw, 360)) <= MAX_SHOT_YAW_DEG_S * 0.10;
        return new Aim(Math.IEEEremainder(bearing, 360), Math.hypot(dx, dy), fieldHeight, stationary);
    }
}
