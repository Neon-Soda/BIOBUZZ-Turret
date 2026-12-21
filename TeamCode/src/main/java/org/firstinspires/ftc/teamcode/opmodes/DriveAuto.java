package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.control.DriveMath;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

/** Low-speed drive commissioning only. No other actuators are selected by this OpMode. */
@Autonomous(name = "BIOBUZZ Straight Auto", group = "BIOBUZZ")
public final class DriveAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        Drive drive = new Drive(hardwareMap);
        try {
            while (opModeInInit()) {
                drive.update();
                telemetry.addData("Forward test", "%.0f mm at up to %.0f%% power",
                        Constants.Drive.AUTO_DISTANCE_MM, 100 * Constants.Drive.AUTO_MAX_POWER);
                telemetry.addLine(drive.isReady() ? "Automatic motion on START. Clear the path."
                        : "Wait for Pinpoint READY before START. For sticks use TeleOp > BIOBUZZ Drive Test.");
                drive.report(telemetry);
                telemetry.update();
                idle();
            }
            if (!opModeIsActive()) return;
            drive.update();
            DriveMath.StraightRun run = new DriveMath.StraightRun(
                    drive.xMm(), drive.yMm(), drive.headingDeg());
            ElapsedTime timer = new ElapsedTime();
            String reason = drive.isReady() ? null : "Pinpoint unavailable at START";
            while (opModeIsActive() && reason == null) {
                drive.update();
                reason = drive.isReady()
                        ? run.stopReason(drive.xMm(), drive.yMm(), drive.headingDeg(), timer.seconds())
                        : "Pinpoint fault";
                if (reason != null || isStopRequested()) break;
                drive.drive(run.forwardInput(), 0, run.turnInput(), false, Constants.Drive.AUTO_MAX_POWER);
                drive.reportWheelCommands(telemetry);
                drive.report(telemetry);
                telemetry.update();
                idle();
            }
            drive.stop();
            while (opModeIsActive()) {
                drive.update();
                telemetry.addData("Drive stopped", reason);
                telemetry.addLine("Run finished. STOP and INIT to repeat.");
                drive.report(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
