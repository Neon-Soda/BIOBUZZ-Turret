package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Constants.Drive;
import org.firstinspires.ftc.teamcode.control.DriveMath.StraightRun;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

public class DriveMathTest {
    private static final double EPS = 1e-9;

    @Test public void wheelSignsFollowForwardLeftCounterclockwiseConvention() {
        assertArrayEquals(new double[] {1, 1, 1, 1}, DriveMath.wheelPowers(1, 0, 0, 0, 1), EPS);
        assertArrayEquals(new double[] {-1, 1, 1, -1}, DriveMath.wheelPowers(0, 1, 0, 0, 1), EPS);
        assertArrayEquals(new double[] {-1, 1, -1, 1}, DriveMath.wheelPowers(0, 0, 1, 0, 1), EPS);
    }

    @Test public void fieldForwardBecomesRobotRightAfterLeftTurn() {
        assertArrayEquals(new double[] {1, -1, -1, 1}, DriveMath.wheelPowers(1, 0, 0, 90, 1), EPS);
    }

    @Test public void wheelCapPreservesCommandRatios() {
        assertArrayEquals(new double[] {-0.1, 0.3, 0.1, 0.1},
                DriveMath.wheelPowers(1, 1, 1, 0, 0.3), EPS);
        assertArrayEquals(new double[] {0.1, 0.1, 0.1, 0.1},
                DriveMath.wheelPowers(0.5, 0, 0, 0, 0.2), EPS);
    }

    @Test public void invalidInputsCommandZero() {
        assertArrayEquals(new double[4], DriveMath.wheelPowers(1, 0, 0, Double.NaN, 1), EPS);
        assertArrayEquals(new double[4], DriveMath.wheelPowers(1, 0, 0, 0, -1), EPS);
    }

    @Test public void autoMeasuresTravelFromStartPose() {
        StraightRun run = new StraightRun(50, 80, 90);
        assertNull(run.stopReason(50, 80, 90, 0));
        assertTrue(run.forwardInput() > 0 && run.forwardInput() <= 1);
        assertEquals("Complete", run.stopReason(50, 80 + Drive.AUTO_DISTANCE_MM, 90, 0.1));
    }

    @Test public void headingCorrectionTakesShortPathAcrossWrap() {
        StraightRun run = new StraightRun(0, 0, 179);
        assertNull(run.stopReason(0, 0, -179, 0));
        assertEquals(-2 * Drive.AUTO_HEADING_KP / Drive.AUTO_MAX_POWER, run.turnInput(), EPS);
    }

    @Test public void autoStopsOnIncorrectMovementOrInvalidPose() {
        StraightRun run = new StraightRun(0, 0, 0);
        assertEquals("Invalid pose", run.stopReason(Double.NaN, 0, 0, 0));
        assertEquals("Wrong travel direction", run.stopReason(-Drive.AUTO_TOLERANCE_MM - 1, 0, 0, 0));
        assertEquals("Overshoot", run.stopReason(Drive.AUTO_DISTANCE_MM + Drive.AUTO_TOLERANCE_MM + 1, 0, 0, 0));
        assertEquals("Lateral limit", run.stopReason(0, -Drive.AUTO_LATERAL_LIMIT_MM, 0, 0));
        assertEquals("Heading limit", run.stopReason(0, 0, Drive.AUTO_HEADING_LIMIT_DEG, 0));
    }

    @Test public void autoStopsOnStallOrTimeout() {
        StraightRun run = new StraightRun(0, 0, 0);
        assertNull(run.stopReason(0, 0, 0, 0));
        assertEquals("No progress", run.stopReason(0, 0, 0, Drive.AUTO_STALL_S));
        assertEquals("Timeout", run.stopReason(0, 0, 0, Drive.AUTO_TIMEOUT_S));
    }
}
