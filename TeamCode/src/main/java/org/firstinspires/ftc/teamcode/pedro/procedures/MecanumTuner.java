// Adapted from Pedro Pathing Quickstart. See LICENSE and docs/PedroTuning.md.
package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Display;
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.Drive;

public final class MecanumTuner extends Procedure {
    public enum Direction {
        @DisplayName("Forward") FORWARD,
        @DisplayName("Reversed") REVERSE
    }

    public MecanumTuner() {
        super("Mecanum Tuner", "Identify motor directions with all four wheels off the floor.");
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Motor directions", "Support the chassis securely with all wheels clear. "
                + "Each step spins one wheel. Check the wheel and direction against the diagram.");
        Direction fl = testMotor(Wheel.FRONT_LEFT, Drive.FRONT_LEFT);
        Direction fr = testMotor(Wheel.FRONT_RIGHT, Drive.FRONT_RIGHT);
        Direction bl = testMotor(Wheel.BACK_LEFT, Drive.BACK_LEFT);
        Direction br = testMotor(Wheel.BACK_RIGHT, Drive.BACK_RIGHT);
        if (fl != bl || fr != br) {
            abort("Front and back directions disagree on one side. Check motor wiring and mounting "
                    + "before using the shared left and right settings.");
        }
        code(Language.JAVA, "// Replace these fields in Constants.Drive.\n"
                + "public static final boolean REVERSE_LEFT = " + (fl == Direction.REVERSE)
                + ", REVERSE_RIGHT = " + (fr == Direction.REVERSE) + ";");
    }

    private Direction testMotor(Wheel wheel, String name) throws InterruptedException {
        Inputs inputs = inputs(name, "Check the wheel against the diagram.");
        Inputs.Field<Boolean> correct = inputs.b("Did the indicated wheel spin?");
        Inputs.Field<Direction> direction = inputs.e("Which way did the motor spin?", Direction.class);
        withDisplay(Display.fourWheelBot(wheel, false), () -> {
            runOpMode(new SpinMotor(name));
            awaitInputs(inputs);
        });
        if (!correct.get()) abort("Check the wiring and configured port for " + name + ".");
        result(name, direction.get());
        return direction.get();
    }

    private static final class SpinMotor extends TuningOpMode<Void> {
        SpinMotor(String name) {
            super(name, "Spin " + name + " at half power for up to three seconds. Keep clear.", true);
        }

        @Override
        protected Void runTuningOpMode() {
            DcMotor motor = hardwareMap.dcMotor.get(name);
            DcMotorSimple.Direction previous = motor.getDirection();
            waitForStart();
            if (!opModeIsActive()) return null;
            try {
                motor.setDirection(DcMotorSimple.Direction.FORWARD);
                ElapsedTime timer = new ElapsedTime();
                motor.setPower(0.5);
                while (opModeIsActive() && timer.seconds() < 3) idle();
            } finally {
                motor.setPower(0);
                motor.setDirection(previous);
            }
            return null;
        }
    }
}
