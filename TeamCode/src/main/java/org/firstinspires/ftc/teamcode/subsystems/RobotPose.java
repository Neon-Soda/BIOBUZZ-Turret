package org.firstinspires.ftc.teamcode.subsystems;

/** Last measured pose, read without updating or resetting the shared Pinpoint. */
public interface RobotPose {
    boolean isReady();
    double xMm();
    double yMm();
    double headingDeg();
}
