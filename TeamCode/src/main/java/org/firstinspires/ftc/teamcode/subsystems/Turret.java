package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.control.ShotCalculator;
import org.firstinspires.ftc.teamcode.control.TurretControl;

import static org.firstinspires.ftc.teamcode.Constants.Turret.*;

public final class Turret {
    private final CRServoImplEx a, b;
    private final TurretControl control = new TurretControl();
    private final TurretEncoder encoder;
    private double angle, goal;

    public Turret(HardwareMap map) {
        a = map.get(CRServoImplEx.class, SERVO_A);
        b = map.get(CRServoImplEx.class, SERVO_B);
        disable();
        encoder = new TurretEncoder(map.get(DcMotor.class, ENCODER_PORT));
        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        a.setPwmRange(range);
        b.setPwmRange(range);
    }

    public void read() { angle = ShotCalculator.turretDegrees(encoder.deltaTicks()); }

    public void command(double now, double dt, double requested) {
        goal = requested;
        control.update(now, dt, goal, angle);
        if (control.fault()) {
            disable();
            return;
        }
        a.setPower(SIGN_A * control.power());
        b.setPower(SIGN_B * control.power());
    }

    public void disable() {
        try {
            a.setPwmDisable();
        } finally {
            b.setPwmDisable();
        }
    }

    public double angle() { return angle; }
    public double goal() { return goal; }
    public double power() { return control.power(); }
    public String faultReason() { return control.faultReason(); }
    public boolean aligned() { return control.atGoal(goal, angle); }
    public boolean motionVerified() { return control.motionVerified(); }
    public boolean fault() { return control.fault(); }
}
