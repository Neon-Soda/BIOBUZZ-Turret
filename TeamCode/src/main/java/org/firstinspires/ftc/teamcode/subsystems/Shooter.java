package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.ShotCalculator;
import org.firstinspires.ftc.teamcode.control.ShotCalculator.Shot;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;

/** Both 5000 motors have independent velocity loops and share a mechanically linked wheel. */
public final class Shooter {
    private final DcMotorEx a, b;
    private final Hood hood;
    private double rpmA, rpmB, target;
    private double spinSince;
    private boolean fault;

    public Shooter(HardwareMap map) {
        a = motor(map, MOTOR_A, REVERSE_A);
        b = motor(map, MOTOR_B, REVERSE_B);
        hood = new Hood(map.get(Servo.class, HOOD));
    }

    private static DcMotorEx motor(HardwareMap map, String name, boolean reversed) {
        DcMotorEx motor = map.get(DcMotorEx.class, name);
        motor.setPower(0);
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return motor;
    }

    public void command(double now, Shot shot) {
        rpmA = ShotCalculator.wheelRpm(a.getVelocity());
        rpmB = ShotCalculator.wheelRpm(b.getVelocity());
        if (fault || shot == null || !shot.valid()) {
            stop();
            return;
        }
        hood.command(now, shot.hood);
        if (target == 0) spinSince = now;
        target = shot.rpm;
        if (!Double.isFinite(rpmA + rpmB) || (now - spinSince > SPIN_CHECK_S
                && (rpmA < MIN_RUNNING_RPM || rpmB < MIN_RUNNING_RPM))) {
            fault = true;
            stop();
            return;
        }
        double ticks = ShotCalculator.ticksPerSecond(target, MOTOR_TURNS_PER_WHEEL);
        a.setVelocity(ticks);
        b.setVelocity(ticks);
    }

    public boolean atSpeed() {
        return !fault && target > 0 && Math.abs(rpmA - target) <= RPM_TOLERANCE
                && Math.abs(rpmB - target) <= RPM_TOLERANCE;
    }

    public boolean hoodReady(double now) {
        return target > 0 && hood.settled(now);
    }

    public void stop() {
        target = 0;
        // Match the active command type. The hub caches power separately from velocity.
        a.setVelocity(0);
        b.setVelocity(0);
    }

    public double rpmA() { return rpmA; }
    public double rpmB() { return rpmB; }
    public double target() { return target; }
    public double hood() { return hood.position(); }
    public boolean fault() { return fault; }
}
