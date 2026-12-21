package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.Constants;

import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;

/** Travel and progress checks for the two forward-only commissioning paths. */
public final class PedroRun {
    private final Pose start, end;
    private final double leftLimit;
    private double previousTime, progressTime, progressX;

    public PedroRun(PedroRoute route, Path path) {
        start = path.get(0);
        end = path.endPose();
        leftLimit = TRAVEL_MARGIN_IN + (route == PedroRoute.CURVE ? CURVE_OFFSET_IN : 0);
    }

    public boolean atStart(Pose pose) {
        return start.distance(pose) <= START_TOLERANCE_IN
                && yawError(pose, start) <= END_YAW_ERROR_DEG;
    }

    private static double yawError(Pose pose, Pose target) {
        return Math.abs(Math.IEEEremainder(Math.toDegrees(pose.heading() - target.heading()), 360));
    }

    /** Return a terminal message on completion or fault. A null result permits the next update. */
    public String stopReason(double elapsed, Pose pose, boolean idle) {
        if (!Double.isFinite(elapsed + pose.x() + pose.y() + pose.heading())) return "Invalid pose or time";
        if (elapsed < previousTime || elapsed - previousTime > Constants.MAX_LOOP_GAP_S) {
            return "Control loop interrupted";
        }
        previousTime = elapsed;
        if (elapsed >= TIMEOUT_S) return "Timeout";
        if (yawError(pose, start) > MAX_YAW_ERROR_DEG) return "Unexpected rotation";
        if (pose.x() < start.x() - START_TOLERANCE_IN) return "Wrong travel direction";
        if (pose.x() > end.x() + TRAVEL_MARGIN_IN) return "Overshoot";
        if (pose.y() < start.y() - TRAVEL_MARGIN_IN || pose.y() > start.y() + leftLimit) {
            return "Lateral limit";
        }
        if (idle) {
            return pose.distance(end) <= END_TOLERANCE_IN && yawError(pose, end) <= END_YAW_ERROR_DEG
                    ? "Complete" : "Endpoint outside tolerance";
        }
        if (pose.x() - progressX >= PROGRESS_IN) {
            progressTime = elapsed;
            progressX = pose.x();
        }
        return elapsed - progressTime >= STALL_S ? "No forward progress" : null;
    }
}
