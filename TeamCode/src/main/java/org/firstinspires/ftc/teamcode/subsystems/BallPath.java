package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.ShotCalculator;

import static org.firstinspires.ftc.teamcode.Constants.BallPath.*;

/** Controls both pickup arms, the independent flower ramp, the gate and both rollers. */
public final class BallPath {
    public enum Mode { IDLE, COLLECT, REVERSE, FEED }

    private final DcMotorEx intake, transfer;
    private final Servo left, right, ramp, gate;
    private boolean deployed;
    private double deployedAt;
    private double transferTargetRpm;
    private boolean active;

    public BallPath(HardwareMap map) {
        intake = roller(map, INTAKE, REVERSE_INTAKE);
        transfer = roller(map, TRANSFER, REVERSE_TRANSFER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        left = map.get(Servo.class, ARM_LEFT);
        right = map.get(Servo.class, ARM_RIGHT);
        ramp = map.get(Servo.class, RAMP);
        gate = map.get(Servo.class, GATE);
    }

    private static DcMotorEx roller(HardwareMap map, String name, boolean reversed) {
        DcMotorEx motor = map.get(DcMotorEx.class, name);
        motor.setPower(0);
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);
        return motor;
    }

    private void setTransferRpm(double rpm) {
        transferTargetRpm = rpm;
        transfer.setVelocity(ShotCalculator.ticksPerSecond(rpm, TRANSFER_RATIO));
    }

    public double transferTargetRpm() { return transferTargetRpm; }

    public double transferRpm() {
        return transfer.getVelocity() / ShotCalculator.ticksPerSecond(1, TRANSFER_RATIO);
    }

    public void command(double now, Mode mode, boolean armsDown, boolean rampDown) {
        active = true;
        gate.setPosition(mode == Mode.FEED ? GATE_OPEN : GATE_CLOSED);
        left.setPosition(armsDown ? LEFT_DOWN : LEFT_UP);
        right.setPosition(armsDown ? RIGHT_DOWN : RIGHT_UP);
        ramp.setPosition(rampDown ? RAMP_DOWN : RAMP_UP);
        if (armsDown && !deployed) deployedAt = now;
        deployed = armsDown;
        double pickupRpm = 0, transferRpm = 0;
        if (mode == Mode.FEED) {
            transferRpm = FEED_RPM;
        } else if (deployed && now - deployedAt >= DEPLOY_TIME_S) {
            double scale = mode == Mode.REVERSE ? -REVERSE_SCALE : mode == Mode.COLLECT ? 1 : 0;
            pickupRpm = scale * INTAKE_RPM;
            transferRpm = scale * TRANSFER_RPM;
        }
        intake.setVelocity(ShotCalculator.ticksPerSecond(pickupRpm, INTAKE_RATIO));
        setTransferRpm(transferRpm);
    }

    public void stop() {
        if (active) gate.setPosition(GATE_CLOSED);
        intake.setVelocity(0);
        setTransferRpm(0);
    }
}
