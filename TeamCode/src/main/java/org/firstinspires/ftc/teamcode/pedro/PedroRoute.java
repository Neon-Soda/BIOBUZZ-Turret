package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;

/** Both routes start at the robot's INIT position. X is forward and Y is left, in inches. */
public enum PedroRoute {
    STRAIGHT, CURVE;

    public Path path() {
        // TODO(robot) Mark the INIT pose and verify both routes finish straight ahead at that heading.
        Pose start = Pose.zero();
        Pose end = new Pose(LENGTH_IN, 0, 0);
        if (this == STRAIGHT) return line(start, end).constant(start);

        // A quadratic Bezier reaches half the control point's lateral offset at t = 0.5.
        Pose control = new Pose(LENGTH_IN / 2, 2 * CURVE_OFFSET_IN);
        return curve(start, control, end).constant(start);
    }
}
