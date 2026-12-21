package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.Constants.BallPath;
import org.firstinspires.ftc.teamcode.Constants.Shooter;
import org.firstinspires.ftc.teamcode.Constants.Turret;
import org.firstinspires.ftc.teamcode.control.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.TurretEncoder;

/** Bench setup only. Remove every linkage, including both turret servo couplings. */
@TeleOp(name = "BIOBUZZ Servo Setup", group = "Setup")
public final class ServoSetup extends LinearOpMode {
    private static final String[] NAMES = {
            BallPath.ARM_LEFT, BallPath.ARM_RIGHT, BallPath.RAMP, BallPath.GATE,
            Shooter.HOOD
    };
    // TODO(robot) Verify center, step and bench travel with non-hood servos unloaded before fitting links.
    private static final double MIN = 0.100, CENTER = 0.500, MAX = 0.900, STEP = 0.005;

    @Override
    public void runOpMode() {
        for (String name : new String[] {Turret.SERVO_A, Turret.SERVO_B}) {
            CRServoImplEx turretServo = hardwareMap.tryGet(CRServoImplEx.class, name);
            if (turretServo != null) turretServo.setPwmDisable();
        }
        DcMotor port = hardwareMap.tryGet(DcMotor.class, Turret.ENCODER_PORT);
        TurretEncoder encoder = port == null ? null : new TurretEncoder(port);
        telemetry.addLine("REMOVE ALL LINKS. Uncouple both turret servos before testing.");
        telemetry.addLine("Positional servos only. Turret CR outputs disabled. Release RB before START.");
        telemetry.addLine(encoder == null ? "Turret encoder port unavailable"
                : "Turret reference captured at INIT. No motor power is commanded.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        int index = 0;
        double position = CENTER;
        ServoImplEx servo = hardwareMap.tryGet(ServoImplEx.class, NAMES[index]);
        boolean released = false;
        boolean enabled = false;
        try {
            while (opModeIsActive()) {
                boolean previous = gamepad1.dpadLeftWasPressed();
                boolean next = gamepad1.dpadRightWasPressed();
                boolean up = gamepad1.dpadUpWasPressed();
                boolean down = gamepad1.dpadDownWasPressed();
                boolean held = gamepad1.right_bumper;

                if (previous || next) {
                    if (enabled) servo.setPwmDisable();
                    enabled = false;
                    released = false;
                    if (previous != next) {
                        index = (index + (next ? 1 : -1) + NAMES.length) % NAMES.length;
                        servo = hardwareMap.tryGet(ServoImplEx.class, NAMES[index]);
                    }
                    position = NAMES[index].equals(Shooter.HOOD) ? Shooter.HOOD_DOWN : CENTER;
                }
                if (!held) {
                    if (enabled) servo.setPwmDisable();
                    enabled = false;
                    released = true;
                } else if (released && servo != null) {
                    if (!enabled) {
                        enabled = true;
                        // The REV controller writes the requested pulse before enabling this channel.
                        servo.setPosition(position);
                    } else if (up != down) {
                        int steps = up ? 1 : -1;
                        position = NAMES[index].equals(Shooter.HOOD)
                                ? Hood.adjust(position, steps)
                                : ShotCalculator.clip(position + steps * STEP, MIN, MAX);
                        servo.setPosition(position);
                    }
                }

                telemetry.addLine("Links OFF | D-pad left/right selects. Hold RB to enable.");
                if (NAMES[index].equals(Shooter.HOOD)) {
                    telemetry.addData("Hood", "Down %.3f | up %.3f | step %.3f",
                            Shooter.HOOD_DOWN, Shooter.HOOD_UP, Shooter.HOOD_STEP);
                } else {
                    telemetry.addLine("Tap up/down for +/-0.005 (0.100 to 0.900).");
                }
                telemetry.addData("Selected", "%s | command %.3f", NAMES[index], position);
                telemetry.addData("Output", servo == null ? "Not configured" : enabled ? "PWM ON"
                        : held ? "Release RB, then press again" : "PWM off");
                if (encoder != null) {
                    int ticks = encoder.deltaTicks();
                    telemetry.addData("Turret encoder", "%+d ticks | %+.2f deg since INIT",
                            ticks, ShotCalculator.turretDegrees(ticks));
                } else {
                    telemetry.addData("Turret encoder port missing", Turret.ENCODER_PORT);
                }
                telemetry.update();
            }
        } finally {
            if (enabled) servo.setPwmDisable();
        }
    }
}
