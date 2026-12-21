package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Superstructure.Goal;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

/** FTC hardware and gamepad bindings. Driver controls mirror the team's FRC trigger layout. */
public final class RobotContainer {
    private final Drive drive;
    private final Superstructure mechanisms;
    private boolean fieldRelative = true, armsDown, rampDown;

    public RobotContainer(HardwareMap map) {
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new Drive(map);
        mechanisms = new Superstructure(map);
    }

    private static double stick(double value) {
        if (Math.abs(value) <= Constants.STICK_DEADBAND) return 0;
        return Math.copySign((Math.abs(value) - Constants.STICK_DEADBAND)
                / (1 - Constants.STICK_DEADBAND), value);
    }

    private void selectCell(Gamepad pad) {
        if (pad.dpadLeftWasPressed()) mechanisms.selectCell(-1);
        if (pad.dpadRightWasPressed()) mechanisms.selectCell(1);
    }

    public void initLoop(Gamepad driver, Gamepad operator, double now) {
        drive.update();
        selectCell(driver);
        selectCell(operator);
        mechanisms.update(now, drive, Goal.IDLE, false, 0, false, false);
    }

    public void periodic(Gamepad driver, Gamepad operator, double now) {
        if (driver.dpad_down && !mechanisms.faulted()) {
            drive.stop();
            mechanisms.disable("Driver stop");
        }
        if (mechanisms.faulted()) {
            drive.stop();
            return;
        }

        drive.update();
        if (driver.xWasPressed()) fieldRelative = !fieldRelative;
        if (driver.yWasPressed() && !driver.dpad_up) drive.resetDriverHeading();
        selectCell(operator);
        mechanisms.adjustManual((operator.yWasPressed() ? 1 : 0) - (operator.aWasPressed() ? 1 : 0),
                (operator.dpadUpWasPressed() ? 1 : 0) - (operator.dpadDownWasPressed() ? 1 : 0));

        boolean intake = driver.left_trigger > Constants.TRIGGER_THRESHOLD;
        boolean fire = driver.right_trigger > Constants.TRIGGER_THRESHOLD;
        boolean armToggle = driver.leftBumperWasPressed();
        boolean rampToggle = driver.rightStickButtonWasPressed();
        if (!mechanisms.armed() && driver.y && driver.dpad_up && !intake && !fire
                && !driver.a && !driver.b && !driver.right_bumper) mechanisms.arm(now);

        if (mechanisms.armed()) {
            if (armToggle) armsDown = !armsDown;
            if (rampToggle) rampDown = !rampDown;
        }
        Goal goal = Goal.IDLE;
        if (driver.right_bumper) goal = Goal.REVERSE;
        else if (driver.b) goal = Goal.MANUAL;
        else if (driver.a || fire) goal = Goal.TRACK;
        else if (intake) goal = Goal.COLLECT;
        double jog = (driver.dpad_left ? 1 : 0) - (driver.dpad_right ? 1 : 0);
        mechanisms.update(now, drive, goal, fire, jog,
                armsDown || goal == Goal.COLLECT || goal == Goal.REVERSE, rampDown);

        if (mechanisms.faulted()) drive.stop();
        else drive.drive(stick(-driver.left_stick_y), stick(-driver.left_stick_x),
                stick(-driver.right_stick_x), fieldRelative,
                driver.left_stick_button ? Constants.Drive.SLOW_SCALE : Constants.Drive.NORMAL_SCALE);
    }

    public void report(Telemetry t) {
        t.addData("Drive", fieldRelative ? "Field | X for robot" : "Robot | X for field");
        drive.report(t);
        mechanisms.report(t);
        if (mechanisms.armed()) t.addData("Arm toggles", "Intake %s | ramp %s",
                armsDown ? "down" : "up", rampDown ? "down" : "up");
    }

    public void stop() {
        drive.stop();
        mechanisms.stop();
    }
}
