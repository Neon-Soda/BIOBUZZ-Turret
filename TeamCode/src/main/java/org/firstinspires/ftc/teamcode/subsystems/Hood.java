package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;
import static org.firstinspires.ftc.teamcode.control.ShotCalculator.clip;

/** Positional hood. Commands are normalized servo positions with no external angle feedback. */
public final class Hood {
    private final Servo servo;
    private double position = HOOD_DOWN;
    private double changedAt;

    /** Construct during INIT. The OpMode clock starts at or after this first command. */
    public Hood(Servo servo) {
        if (!(HOOD_MIN >= 0 && HOOD_MAX <= 1 && HOOD_TRAVEL > 0)) {
            throw new IllegalArgumentException("Check HOOD_DOWN and HOOD_UP");
        }
        this.servo = servo;
        servo.setPosition(HOOD_DOWN);
    }

    public static double adjust(double from, int steps) {
        double step = Math.copySign(HOOD_STEP, HOOD_UP - HOOD_DOWN);
        return clip(from + steps * step, HOOD_MIN, HOOD_MAX);
    }

    public void command(double now, double requested) {
        if (!Double.isFinite(requested)) return;
        double next = clip(requested, HOOD_MIN, HOOD_MAX);
        if (Math.abs(next - position) < HOOD_DEADBAND) return;
        servo.setPosition(next);
        position = next;
        changedAt = now;
    }

    public boolean settled(double now) { return now - changedAt >= HOOD_SETTLE_S; }
    public double position() { return position; }
}
