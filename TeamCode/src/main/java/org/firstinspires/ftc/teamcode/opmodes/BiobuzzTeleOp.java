package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotContainer;

@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public final class BiobuzzTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotContainer robot = new RobotContainer(hardwareMap);
        ElapsedTime clock = new ElapsedTime();
        telemetry.setMsTransmissionInterval(100);
        try {
            while (opModeInInit()) {
                robot.initLoop(gamepad1, gamepad2, clock.seconds());
                telemetry.addLine("Keep still for Pinpoint. D-pad left/right selects a CELL.");
                robot.report(telemetry);
                telemetry.update();
                idle();
            }
            while (opModeIsActive()) {
                robot.periodic(gamepad1, gamepad2, clock.seconds());
                robot.report(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            robot.stop();
        }
    }
}
