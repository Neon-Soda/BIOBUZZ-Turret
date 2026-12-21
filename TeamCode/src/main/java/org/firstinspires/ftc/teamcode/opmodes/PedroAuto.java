package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.PedroDrive;
import org.firstinspires.ftc.teamcode.pedro.PedroRoute;
import org.firstinspires.ftc.teamcode.pedro.PedroRun;
import org.firstinspires.ftc.teamcode.subsystems.Hood;

import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;
import static org.firstinspires.ftc.teamcode.Constants.Shooter.HOOD;

/** One low-power pass. Lower the hood once during INIT when installed. */
@Autonomous(name = "BIOBUZZ Pedro Auto", group = "BIOBUZZ")
public final class PedroAuto extends LinearOpMode {
    private PedroRoute route = PedroRoute.STRAIGHT;
    private PedroDrive drive;

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Keep still. Resetting Pinpoint.");
        telemetry.update();
        try {
            Servo hoodServo = hardwareMap.tryGet(Servo.class, HOOD);
            Hood hood = hoodServo == null ? null : new Hood(hoodServo);
            drive = new PedroDrive(hardwareMap, () -> !isStopRequested() && isStarted());
            while (opModeInInit()) {
                if (gamepad1.dpad_left) route = PedroRoute.STRAIGHT;
                if (gamepad1.dpad_right) route = PedroRoute.CURVE;
                drive.update();
                if (hood == null) telemetry.addLine("Hood not configured");
                else telemetry.addData("Hood command", "%.3f | down", hood.position());
                telemetry.addLine("D-pad left: straight | right: curve left and back to center");
                telemetry.addData("Clear path", "%.0f in forward | %.0f in left | %.0f%% power cap",
                        LENGTH_IN, route == PedroRoute.CURVE ? CURVE_OFFSET_IN : 0, 100 * MAX_WHEEL_POWER);
                report("INIT");
                idle();
            }
            if (!opModeIsActive()) return;
            String result = runPath();
            drive.stop();
            while (opModeIsActive()) {
                drive.update();
                report(result);
                idle();
            }
        } catch (RuntimeException failure) {
            if (drive != null) drive.stop();
            while (opModeIsActive() || opModeInInit()) {
                telemetry.addData("Pedro stopped", "%s: %s", failure.getClass().getSimpleName(), failure.getMessage());
                telemetry.update();
                idle();
            }
        } finally {
            if (drive != null) drive.stop();
        }
    }

    private String runPath() {
        Path path = route.path();
        PedroRun guard = new PedroRun(route, path);
        drive.update();
        if (!drive.isReady()) return "Pinpoint unavailable at START";
        if (!guard.atStart(drive.pose())) return "Start pose changed. Re-init while still.";
        drive.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            if (gamepad1.b) return "Driver abort";
            drive.update();
            if (!drive.isReady() || drive.invalidPower()) return drive.status();
            String result = guard.stopReason(timer.seconds(), drive.pose(), drive.idle());
            if (result != null) return result;
            report("Following | B to abort");
            idle();
        }
        return "Stopped";
    }

    private void report(String state) {
        telemetry.addData("Pedro", "%s | %s", route, state);
        telemetry.addData("Pinpoint", drive.status());
        if (drive.isReady()) {
            telemetry.addData("Pose", "X %.2f in | Y %.2f in | yaw %+.1f deg",
                    drive.pose().x(), drive.pose().y(), drive.headingDeg());
        }
        telemetry.update();
    }
}
