package org.firstinspires.ftc.teamcode;

/** All dimensions use mm, angles use degrees, and speeds use output RPM unless stated otherwise. */
public final class Constants {
    private Constants() {}

    // TODO(robot) Count ticks per bare 5000 shaft turn and verify the 12 V no-load speed.
    public static final double MOTOR_TICKS_PER_REV = 28.0; // goBILDA 5000, quadrature
    public static final double MOTOR_FREE_RPM = 5800.0;     // Nominal no-load speed at 12 V
    // TODO(robot) Check both gamepads for stick drift and accidental trigger activation.
    public static final double STICK_DEADBAND = 0.06;
    public static final double TRIGGER_THRESHOLD = 0.35;
    // TODO(robot) Measure loop gaps with vision and telemetry active. Verify a delayed loop stops outputs.
    public static final double MAX_LOOP_GAP_S = 0.15;

    public static final class Drive {
        // TODO(robot) Match all four wheel names and the Pinpoint I2C name to the Driver Station configuration.
        public static final String FRONT_LEFT = "frontLeft", FRONT_RIGHT = "frontRight";
        public static final String BACK_LEFT = "backLeft", BACK_RIGHT = "backRight";
        public static final String PINPOINT = "pinpoint";
        // TODO(robot) Check each wheel on supports, then verify forward, strafe left and CCW turn at low power.
        public static final boolean REVERSE_LEFT = true, REVERSE_RIGHT = false;
        // TODO(robot) Verify the installed gearbox and pulley teeth. Measure loaded wheel rollout.
        public static final double MOTOR_TURNS_PER_WHEEL = 19.2 * 24.0 / 24.0;
        public static final double WHEEL_DIAMETER_MM = 104.0;
        // TODO(robot) Test both drive scales with the full robot mass and check braking distance.
        public static final double NORMAL_SCALE = 0.8, SLOW_SCALE = 0.3;

        // TODO(robot) Turn in place about the wheel midpoint and tune loaded pod offsets to minimize XY drift.
        public static final double X_POD_LEFT_MM = 80.0, Y_POD_FORWARD_MM = -112.863;
        // TODO(robot) Push forward for +X and left for +Y. Check that a CCW turn increases heading.
        public static final boolean REVERSE_X_POD = false, REVERSE_Y_POD = false;

        // TODO(robot) Mark the test distance and leave braking clearance at the selected power cap.
        public static final double AUTO_DISTANCE_MM = 500.0, AUTO_MAX_POWER = 0.25;
        // TODO(robot) Time normal travel and confirm the timeout and no-progress stop on test data.
        public static final double AUTO_TIMEOUT_S = 4.0, AUTO_STALL_S = 0.6;
        // TODO(robot) Tune distance and heading gains for straight travel without overshoot or oscillation.
        public static final double AUTO_KP = 0.004, AUTO_HEADING_KP = 0.018;
        // TODO(robot) Compare stopping error, sideways drift and yaw against the available test area.
        public static final double AUTO_TOLERANCE_MM = 25.0, AUTO_LATERAL_LIMIT_MM = 100.0;
        public static final double AUTO_HEADING_LIMIT_DEG = 15.0;
    }

    /** Limits for the short commissioning routes only. Pedro path coordinates are in inches. */
    public static final class Pedro {
        public static final double MM_PER_INCH = 25.4;
        // TODO(robot) Check actual speed and stopping distance at the commissioning power cap.
        public static final double MAX_WHEEL_POWER = 0.25;
        public static final double MAX_SPEED_IN_S = 12.0;
        // TODO(robot) Mark both test paths on the floor and check clearance for the entire robot.
        public static final double LENGTH_IN = 24.0, CURVE_OFFSET_IN = 4.0;
        // TODO(robot) Log run time and progress on both paths. Verify stall and excess travel detection.
        public static final double TIMEOUT_S = 6.0, STALL_S = 0.9;
        public static final double PROGRESS_IN = 0.4, TRAVEL_MARGIN_IN = 3.0;
        // TODO(robot) Measure start drift, endpoint error and peak yaw across repeated runs.
        public static final double START_TOLERANCE_IN = 1.0, END_TOLERANCE_IN = 1.5;
        public static final double MAX_YAW_ERROR_DEG = 15.0, END_YAW_ERROR_DEG = 5.0;
    }

    public static final class BallPath {
        // TODO(robot) Match motor, encoder and servo channels to the names in the wiring guide.
        public static final String INTAKE = "intake", TRANSFER = "transfer";
        public static final String ARM_LEFT = "intakeArmLeft", ARM_RIGHT = "intakeArmRight";
        public static final String RAMP = "rampArm", GATE = "gate";
        // TODO(robot) Verify positive intake pulls inward and positive transfer moves toward the shooter.
        public static final boolean REVERSE_INTAKE = false, REVERSE_TRANSFER = false;
        // Motor revolutions per roller revolution. See docs/CAD.md for the belt stages.
        // TODO(robot) Count the intake pulleys and confirm both pickup rollers turn together.
        public static final double INTAKE_RATIO = (60.0 / 20.0) * (40.0 / 40.0);
        // TODO(robot) Count the inferred 60T intermediate pulley and check the 37T to 53T stage.
        public static final double TRANSFER_RATIO = (60.0 / 20.0) * (53.0 / 37.0);
        // TODO(robot) Compare commanded and measured roller speeds, then test pickup and feed with one ball.
        public static final double INTAKE_RPM = 1150, TRANSFER_RPM = 720, FEED_RPM = 900;
        // TODO(robot) Check that reverse clears a ball without throwing it out too fast.
        public static final double REVERSE_SCALE = 0.55;
        // TODO(robot) Measure the slower arm's deployment time before starting either roller.
        public static final double DEPLOY_TIME_S = 0.35;

        // TODO(robot) Check both servo directions uncoupled. Match left and right arm heights at both ends.
        public static final double LEFT_UP = 0.46, LEFT_DOWN = 0.62;
        public static final double RIGHT_UP = 0.54, RIGHT_DOWN = 0.38;
        // TODO(robot) Confirm ramp direction and leave clearance at both stops throughout intake travel.
        public static final double RAMP_UP = 0.46, RAMP_DOWN = 0.60;
        // TODO(robot) Verify gate direction. Closed must retain a ball and open must clear the ball path.
        public static final double GATE_CLOSED = 0.45, GATE_OPEN = 0.58;
    }

    public static final class Turret {
        // TODO(robot) Confirm both turret channels are configured as Continuous Rotation Servo.
        public static final String SERVO_A = "turretA", SERVO_B = "turretB";
        // TODO(robot) Check Control Hub Encoder 0 reads the turret while Motor 0 powers the front-left wheel.
        public static final String ENCODER_PORT = Drive.FRONT_LEFT;
        // TODO(robot) From the forward INIT index, verify about 1,743 counts per 30 degrees of turret travel.
        public static final double ENCODER_TURNS_PER_TURRET = 120.0 / 47.0;
        public static final double TICKS_PER_TURN = 8192.0 * ENCODER_TURNS_PER_TURRET;
        // TODO(robot) In Servo Setup, turn the uncoupled turret left by hand. The displayed angle must increase.
        public static final double ENCODER_SIGN = -1.0;
        // TODO(robot) Verify the 80T to 20T and 30T to 120T meshes give one servo turn per turret turn.
        public static final double SERVO_TURNS_PER_TURRET = (20.0 / 80.0) * (120.0 / 30.0);
        // TODO(robot) With both gears disengaged, check the programmed PWM range and zero drift at 1500 us.
        public static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;
        // TODO(robot) Verify each servo separately before coupling. Both must drive a positive command CCW.
        public static final double SIGN_A = 1.0, SIGN_B = 1.0;

        // Independent soft stops from the forward INIT zero, viewed from above.
        // TODO(robot) Check right and left clearance by hand with power off. Reserve room for cable slack and coast.
        public static final double NEGATIVE_LIMIT_DEG = -180.0; // Right, clockwise
        public static final double POSITIVE_LIMIT_DEG = +180.0; // Left, counterclockwise
        // TODO(robot) Check D-pad left increases the angle and short taps give controllable steps.
        public static final double JOG_DEG_PER_S = 35;
        // TODO(robot) Check boundary jitter cannot start a rewind. Time both sweeps through reacquisition.
        public static final double WRAP_CONFIRM_S = Vision.MAX_AGE_S + 0.04, WRAP_TIMEOUT_S = 5.0;

        // TODO(robot) Measure coast after neutral in both directions with the loaded turret, away from stops.
        public static final double BRAKE_LEAD_S = 0.040, FINE_ZONE_DEG = 20;
        // TODO(robot) Measure the smallest repeatable CR pulse and the wait needed for motion to settle.
        public static final double PULSE_S = 0.020, SETTLE_S = 0.08;
        // TODO(robot) Compare the slowest normal motion with a frozen encoder trace to check stall detection.
        public static final double STALL_S = 0.30, PROGRESS_DEG = 1.0;
        // TODO(robot) Check overtravel allowance against physical clearance and settled speed against encoder noise.
        public static final double OVERTRAVEL_DEG = 3.0, SETTLED_DEG_PER_S = 12;
        // TODO(robot) Log peak encoder speed during a sweep. Confirm count jumps still trip the fault.
        public static final double MAX_FEEDBACK_DEG_PER_S = 850.0 / SERVO_TURNS_PER_TURRET;
        // TODO(robot) Check small corrections converge before the reversal cutoff without hunting.
        public static final int MAX_CORRECTION_REVERSALS = 4;
        // TODO(robot) Measure repeatable aiming error and confirm noise alone cannot satisfy motion verification.
        public static final double TOLERANCE_DEG = 2.0, PROOF_MOTION_DEG = 2.5;
    }

    public static final class Shooter {
        // TODO(robot) Match both motor names and encoders to their ports. Verify the hood is a positional servo.
        public static final String MOTOR_A = "shooterA", MOTOR_B = "shooterB", HOOD = "hood";
        // TODO(robot) Check each motor uncoupled. The meshed gears must counter-rotate and both RPM readings rise positive.
        public static final boolean REVERSE_A = false, REVERSE_B = true;
        // TODO(robot) Verify both gear stages and compare calculated wheel RPM to a tachometer.
        public static final double MOTOR_TURNS_PER_WHEEL = (48.0 / 48.0) * (30.0 / 20.0);
        // TODO(robot) Measure the sustainable wheel speed and steady RPM variation under load.
        public static final double RPM_TOLERANCE = 90, MAX_RPM = 3400;
        // TODO(robot) Check both spin-up traces against the minimum RPM and time allowed at low battery.
        public static final double SPIN_CHECK_S = 0.55, MIN_RUNNING_RPM = 250;

        // TODO(robot) Verify the lowering direction before coupling. INIT commands DOWN just clear of the lower stop.
        public static final double HOOD_DOWN = 0.36;
        // TODO(robot) Measure the upper endpoint without binding. Recheck the shot table after changing either end.
        public static final double HOOD_UP = 0.64;
        public static final double HOOD_MIN = Math.min(HOOD_DOWN, HOOD_UP);
        public static final double HOOD_MAX = Math.max(HOOD_DOWN, HOOD_UP);
        public static final double HOOD_TRAVEL = HOOD_MAX - HOOD_MIN;
        // TODO(robot) Time full hood travel under load and check a single manual step exceeds the deadband.
        public static final double HOOD_SETTLE_S = 0.30, HOOD_DEADBAND = 0.004;
        // TODO(robot) Save a repeatable stationary shot as the manual wheel and hood preset.
        public static final double MANUAL_RPM = 1850, MANUAL_HOOD = 0.48;
        // TODO(robot) Test the lowest useful RPM and the smallest repeatable speed and hood adjustments.
        public static final double MIN_MANUAL_RPM = 1000, RPM_STEP = 50, HOOD_STEP = 0.005;
        // TODO(robot) Time the ready dwell, single-ball gate pulse and wheel recovery between shots.
        public static final double READY_TIME_S = 0.15, GATE_PULSE_S = 0.20, RECOVER_S = 0.25;
        // TODO(robot) Keep feed locked until dry checks pass for gate direction, turret, hood and both wheels.
        public static final boolean FEED_ENABLED = false;
    }

    public static final class Vision {
        // Fixed geometry from Main Assembly.step. Update from CAD if the mount or turret changes.
        // See docs/CAD.md for the coordinate transform.
        // Chassis center on the nominal floor to bearing midpoint (#668205 and #668220).
        public static final double PIVOT_FORWARD_MM = 4.173;
        public static final double PIVOT_LEFT_MM = 0.0;     // Bearing lies on the chassis centerline.
        public static final double PIVOT_HEIGHT_MM = 260.670; // With 104 mm wheels.

        // Bearing midpoint to lens aperture (#1209494), rotating with the turret.
        // The aperture approximates the optical center. At zero it is 130.030 mm ahead of chassis center.
        public static final double CAMERA_FORWARD_MM = 125.857;
        public static final double CAMERA_LEFT_MM = 0.0;    // Lens lies on the shooter centerline.
        public static final double CAMERA_UP_MM = 89.284;
        public static final double CAMERA_HEIGHT_MM = PIVOT_HEIGHT_MM + CAMERA_UP_MM; // 349.954 mm

        // Optical axis (#670103) relative to the shooter. The encoder supplies turret yaw at exposure.
        public static final double PITCH_DEG = 60.0;        // Up from horizontal.
        public static final double YAW_DEG = 0.0;           // Aligned with the shooter. Positive turns left.
        public static final double ROLL_DEG = 0.0;          // Upright camera.

        // TODO(robot) Match the USB name and pipeline. Verify all four CELL tags return camera-space poses.
        public static final String LIMELIGHT = "limelight";
        public static final int PIPELINE = 0;
        // TODO(robot) Log frame ages and actual poll rate under load. Verify loss of fresh frames inhibits feed.
        public static final int POLL_HZ = 60;
        public static final double MAX_AGE_S = 0.14;

        // TODO(robot) Measure consistent lateral shot bias at several ranges before applying a trim.
        public static final double AIM_TRIM_DEG = 0.0;      // Start with no correction. Positive aims left.
        // TODO(robot) Compare stationary Pinpoint noise to slow translation and turning. Only allow settled shots.
        public static final double MAX_SHOT_SPEED_MM_S = 150;
        public static final double MAX_SHOT_YAW_DEG_S = 12;
        // TODO(robot) Check measured tag spacing at near and far distances. Reject inconsistent clusters.
        public static final double MAX_CLUSTER_SPREAD_MM = 380.0; // Largest allowed pairwise tag distance.
    }
}
