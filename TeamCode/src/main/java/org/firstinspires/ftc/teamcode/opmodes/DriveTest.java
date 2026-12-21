package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive;

import static org.firstinspires.ftc.teamcode.Constants.Drive.SLOW_SCALE;

/** Manual, robot-relative checkout of the four drive motors without any other hardware. */
@TeleOp(name = "BIOBUZZ Drive Test", group = "BIOBUZZ")
public final class DriveTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Drive drive = Drive.wheelsOnly(hardwareMap);
        try {
            telemetry.setMsTransmissionInterval(100);
            telemetry.addLine("Center gamepad 1 sticks before START. Four drive motors only.");
            telemetry.addData("Robot-relative", "Power cap %.0f%% | No Pinpoint required", 100 * SLOW_SCALE);
            telemetry.update();
            waitForStart();
            while (opModeIsActive() && !gamepad1.dpad_down) {
                double y = gamepad1.left_stick_y, x = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
                drive.driveSticks(y, x, turn, false, SLOW_SCALE);
                telemetry.addLine("Gamepad 1 | Left stick: drive/strafe | Right X: turn | D-pad down: stop");
                telemetry.addData("Sticks", "LY %+.2f | LX %+.2f | RX %+.2f", y, x, turn);
                drive.reportWheelCommands(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
