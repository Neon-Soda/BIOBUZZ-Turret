package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Constants.BallPath;
import org.firstinspires.ftc.teamcode.Constants.Shooter;
import org.firstinspires.ftc.teamcode.Constants.Turret;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.control.ShotCalculator.SHOTS;
import static org.junit.Assert.*;

public class ShotCalculatorTest {
    @Test public void convertsMechanismRpmThroughEveryReduction() {
        assertEquals(1400, ShotCalculator.ticksPerSecond(1000, BallPath.INTAKE_RATIO), 1e-6);
        assertEquals(159.0 / 37.0, BallPath.TRANSFER_RATIO, 1e-6);
        double ticks = ShotCalculator.ticksPerSecond(2000, Shooter.MOTOR_TURNS_PER_WHEEL);
        assertEquals(1400, ticks, 1e-6);
        assertEquals(2000, ShotCalculator.wheelRpm(ticks), 1e-6);
        assertEquals(-2000, ShotCalculator.wheelRpm(-ticks), 1e-6);
        assertEquals(30, ShotCalculator.turretDegrees((int) (1743 * Turret.ENCODER_SIGN)), 0.02);
    }

    @Test public void interpolatesBothSetpointsAndIncludesBothEndpoints() {
        double[] a = SHOTS[0], b = SHOTS[1];
        double[] last = SHOTS[SHOTS.length - 1];
        assertEquals(a[1], ShotCalculator.forRange(a[0]).rpm, 1e-6);
        assertEquals(last[1], ShotCalculator.forRange(last[0]).rpm, 1e-6);
        ShotCalculator.Shot shot = ShotCalculator.forRange((a[0] + b[0]) / 2);
        assertEquals((a[1] + b[1]) / 2, shot.rpm, 1e-6);
        assertEquals((a[2] + b[2]) / 2, shot.hood, 1e-6);
    }

    @Test public void rejectsBadRangeAndUnsafeSetpoints() {
        assertNull(ShotCalculator.forRange(Double.NaN));
        assertNull(ShotCalculator.forRange(SHOTS[0][0] - 1));
        assertNull(ShotCalculator.forRange(SHOTS[SHOTS.length - 1][0] + 1));
        assertFalse(new ShotCalculator.Shot(Shooter.MAX_RPM + 1, 0.5).valid());
        assertFalse(new ShotCalculator.Shot(1000, Shooter.HOOD_MIN - 0.01).valid());
        assertFalse(new ShotCalculator.Shot(1000, Double.NaN).valid());
    }

    @Test public void configuredTableIsOrderedReachableAndWithinBounds() {
        double last = 0;
        for (double[] row : SHOTS) {
            assertTrue(row[0] > last);
            assertTrue(new ShotCalculator.Shot(row[1], row[2]).valid());
            assertTrue(row[1] * Shooter.MOTOR_TURNS_PER_WHEEL
                    < org.firstinspires.ftc.teamcode.Constants.MOTOR_FREE_RPM);
            last = row[0];
        }
        assertTrue(Shooter.HOOD_STEP > Shooter.HOOD_DEADBAND);
    }
}
