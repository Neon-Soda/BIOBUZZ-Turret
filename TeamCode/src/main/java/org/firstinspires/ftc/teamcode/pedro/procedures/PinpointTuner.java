// Adapted from Pedro Pathing Quickstart. See LICENSE and docs/PedroTuning.md.
package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.pedro.PedroConfig;

import java.util.function.Function;

public final class PinpointTuner extends Procedure {
    private final Function<HardwareMap, Drivetrain> drive;

    public PinpointTuner(Function<HardwareMap, Drivetrain> drive) {
        super("Pinpoint Tuner", "Measure the two four-bar pod directions and offsets.");
        this.drive = drive;
    }

    @Override
    public void run() throws InterruptedException {
        boolean reverseX = runOpMode(new PodDirection(true));
        boolean reverseY = runOpMode(new PodDirection(false));
        Function<HardwareMap, Localizer> localizer = map -> uncorrected(map, reverseX, reverseY);
        Inputs method = inputs("Offset measurement", "Manual uses a hand turn. Automatic powers "
                + "the drivetrain for five seconds and requires verified wheel directions.");
        Inputs.Field<AutoOffsets.Method> selection = method.e("Method", AutoOffsets.Method.class)
                .withDefault(AutoOffsets.Method.MANUAL);
        awaitInputs(method);
        Vector2D offset;
        if (selection.get() == AutoOffsets.Method.AUTOMATIC) {
            Vector2D center = runOpMode(new AutoOffsets(localizer, drive));
            offset = Vector2D.cartesian(-center.x(), -center.y());
        } else {
            offset = runOpMode(new ManualOffsets(localizer));
        }

        // The forward pod has a lateral offset. The strafe pod has a longitudinal offset.
        double xLeftMm = offset.y() * Constants.Pedro.MM_PER_INCH;
        double yForwardMm = offset.x() * Constants.Pedro.MM_PER_INCH;
        if (!Double.isFinite(xLeftMm) || !Double.isFinite(yForwardMm)) {
            abort("Invalid offset measurement. Check the Pinpoint and both pods.");
        }
        result("REVERSE_X_POD", reverseX);
        result("REVERSE_Y_POD", reverseY);
        result("X_POD_LEFT_MM", xLeftMm);
        result("Y_POD_FORWARD_MM", yForwardMm);
        code(Language.JAVA, "// Replace these fields in Constants.Drive. Offsets are already in mm.\n"
                + "public static final boolean REVERSE_X_POD = " + reverseX
                + ", REVERSE_Y_POD = " + reverseY + ";\n"
                + "public static final double X_POD_LEFT_MM = " + xLeftMm
                + ", Y_POD_FORWARD_MM = " + yForwardMm + ";");
    }

    private static Localizer uncorrected(HardwareMap map, boolean reverseX, boolean reverseY) {
        PinpointConfig config = PedroConfig.pinpointConfig();
        config.xPodDirection.set(reverseX ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
        config.yPodDirection.set(reverseY ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
        config.xPodOffset.set(0.0);
        config.yPodOffset.set(0.0);
        config.globalDistanceUnit.set(DistanceUnit.INCH);
        return new PinpointLocalizer(map, config);
    }

    static void zeroPose(Localizer localizer) {
        localizer.setPose(Pose.zero());
        long start = System.nanoTime();
        do {
            localizer.update();
        } while ((Math.abs(localizer.pose().x()) > 0.5
                || Math.abs(localizer.pose().y()) > 0.5
                || Math.abs(localizer.pose().heading()) > 0.05)
                && System.nanoTime() - start < 100000000L);
    }

    private static final class PodDirection extends TuningOpMode<Boolean> {
        private final boolean forward;

        PodDirection(boolean forward) {
            super(forward ? "Forward direction" : "Strafe direction",
                    "Wait for the pose display. Push the robot " + (forward ? "forward" : "left")
                            + " at least five inches without turning, then press Stop.", true);
            this.forward = forward;
        }

        @Override
        protected Boolean runTuningOpMode() throws InterruptedException {
            Localizer localizer = uncorrected(hardwareMap, false, false);
            Pose pose = measure(localizer, this);
            double distance = forward ? pose.x() : pose.y();
            if (!Double.isFinite(distance) || Math.abs(distance) < 5) {
                throw new IllegalStateException("Expected at least five inches of travel. Check pod ports.");
            }
            return distance < 0;
        }
    }

    private static final class ManualOffsets extends TuningOpMode<Vector2D> {
        private final Function<HardwareMap, Localizer> localizer;

        ManualOffsets(Function<HardwareMap, Localizer> localizer) {
            super("Manual offsets", "Wait for the pose display. Rotate the chassis in place "
                    + "180 degrees counterclockwise by hand, then press Stop.", true);
            this.localizer = localizer;
        }

        @Override
        protected Vector2D runTuningOpMode() throws InterruptedException {
            return AutoOffsets.turnOffset(measure(localizer.apply(hardwareMap), this));
        }
    }

    private static Pose measure(Localizer localizer, TuningOpMode<?> mode) throws InterruptedException {
        Thread.sleep(1000);
        mode.waitForStart();
        zeroPose(localizer);
        Pose pose = Pose.zero();
        while (!mode.isStopRequested()) {
            localizer.update();
            // The driver may already have reset the position after Stop.
            if (!mode.isStopRequested()) pose = localizer.pose();
            mode.telemetry.addData("Pose (in)", pose);
            mode.telemetry.update();
        }
        return pose;
    }
}
