package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static org.firstinspires.ftc.teamcode.Constants.Drive.*;

/** Fresh configurations for each Follower and tuning procedure. */
public final class PedroConfig {
    private PedroConfig() {}

    public static MecanumConfig driveConfig() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set(FRONT_LEFT);
            c.frontRightName.set(FRONT_RIGHT);
            c.backLeftName.set(BACK_LEFT);
            c.backRightName.set(BACK_RIGHT);
            Direction left = REVERSE_LEFT ? Direction.REVERSE : Direction.FORWARD;
            Direction right = REVERSE_RIGHT ? Direction.REVERSE : Direction.FORWARD;
            c.frontLeftDirection.set(left);
            c.backLeftDirection.set(left);
            c.frontRightDirection.set(right);
            c.backRightDirection.set(right);
            // TODO(robot) Check stopping distance on stick release in Driving Test.
            c.manualBrakeMode.set(true);
        });
    }

    public static PinpointConfig pinpointConfig() {
        return new PinpointConfig(c -> {
            c.name.set(PINPOINT);
            c.offsetUnits.set(DistanceUnit.MM);
            c.xPodOffset.set(X_POD_LEFT_MM);
            c.yPodOffset.set(Y_POD_FORWARD_MM);
            c.xPodDirection.set(REVERSE_X_POD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
            c.yPodDirection.set(REVERSE_Y_POD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
            // TODO(robot) Verify the four-bar scale with 24-inch pushes forward (+X) and left (+Y).
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
        });
    }

    /**
     * Provisional inch/radian model for initial testing. Replace the lambda body with
     * the measured Foresight AutoTune output. Keep route-specific limits in PedroDrive.
     */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            // TODO(robot) Copy Foresight translation and heading gains measured at match weight.
            c.forwardTranslational.set(Controller.proportional(0.075));
            c.strafeTranslational.set(Controller.proportional(0.095));
            c.headingFeedback.set(Controller.proportional(0.85));
            // TODO(robot) Copy coast and brake kV from the same AutoTune run.
            c.coast.set(Controller.proportionalFeedforward(1.0 / 55.0));
            c.brake.set(Controller.proportionalFeedforward(1.0 / 55.0));
            // TODO(robot) Fit heading, forward and strafe braking on field tiles.
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.02));
            c.linearBrakeCoefficients.set(Matrix.diag(0.04, 0.04));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.006, 0.008));
            // TODO(robot) Measure peak speeds (in/s) and coast decelerations (in/s^2) on both axes.
            c.maxAchievableForwardVelocity.set(55.0);
            c.maxAchievableStrafeVelocity.set(43.0);
            c.naturalForwardDeceleration.set(32.0);
            c.naturalStrafeDeceleration.set(38.0);
        });
    }
}
