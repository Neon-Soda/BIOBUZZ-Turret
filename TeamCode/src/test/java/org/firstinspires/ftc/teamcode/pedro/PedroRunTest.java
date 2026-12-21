package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.Constants.Pedro.*;
import static org.junit.Assert.*;

public class PedroRunTest {
    private static PedroRun run(PedroRoute route) { return new PedroRun(route, route.path()); }

    @Test public void drivetrainAndLocalizationShareTeleOpWiringAndUnits() {
        MecanumConfig motors = PedroConfig.driveConfig();
        assertEquals(Constants.Drive.FRONT_LEFT, motors.frontLeftName.get());
        assertEquals(Constants.Drive.FRONT_RIGHT, motors.frontRightName.get());
        assertEquals(Constants.Drive.BACK_LEFT, motors.backLeftName.get());
        assertEquals(Constants.Drive.BACK_RIGHT, motors.backRightName.get());
        assertEquals(Constants.Drive.REVERSE_LEFT, motors.frontLeftDirection.get() == DcMotorSimple.Direction.REVERSE);
        assertEquals(Constants.Drive.REVERSE_RIGHT, motors.frontRightDirection.get() == DcMotorSimple.Direction.REVERSE);
        assertEquals(motors.frontLeftDirection.get(), motors.backLeftDirection.get());
        assertEquals(motors.frontRightDirection.get(), motors.backRightDirection.get());

        PinpointConfig pods = PedroConfig.pinpointConfig();
        assertEquals(Constants.Drive.PINPOINT, pods.name.get());
        assertEquals(DistanceUnit.MM, pods.offsetUnits.get());
        assertEquals(DistanceUnit.INCH, pods.globalDistanceUnit.get());
        assertEquals(Constants.Drive.X_POD_LEFT_MM, pods.xPodOffset.get(), 0);
        assertEquals(Constants.Drive.Y_POD_FORWARD_MM, pods.yPodOffset.get(), 0);
        assertEquals(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD, pods.podType.get());
    }

    @Test public void limitsCombinedWheelPowerPreservingTheRequestedDirection() {
        DrivePowers small = new DrivePowers(0.05, 0, 0);
        assertSame(small, PedroDrive.limit(small));
        assertNull(PedroDrive.limit(new DrivePowers(Double.NaN, 0, 0)));
        assertNull(PedroDrive.limit(new DrivePowers(0, 0, Double.POSITIVE_INFINITY)));
        for (int x = -1; x <= 1; x++) {
            for (int y = -1; y <= 1; y++) {
                for (int turn = -1; turn <= 1; turn++) {
                    DrivePowers p = PedroDrive.limit(new DrivePowers(0.5 * x, y, 0.8 * turn));
                    assertTrue(Math.abs(p.forward()) + Math.abs(p.strafe()) + Math.abs(p.turn())
                            <= MAX_WHEEL_POWER + 1e-9);
                    assertEquals(0.5 * x * p.strafe(), y * p.forward(), 1e-9);
                    assertEquals(0.8 * turn * p.forward(), 0.5 * x * p.turn(), 1e-9);
                }
            }
        }
    }

    @Test public void verifiesTheStartingPoseAndAcceptsWrappedYaw() {
        PedroRun run = run(PedroRoute.STRAIGHT);
        assertTrue(run.atStart(new Pose(0, 0, Math.toRadians(-1))));
        assertFalse(run.atStart(new Pose(START_TOLERANCE_IN + 0.1, 0)));
        assertFalse(run.atStart(new Pose(0, 0, Math.PI)));
        assertFalse(run.atStart(new Pose(Double.NaN, 0)));
    }

    @Test public void stalledOrDelayedLoopsCannotContinue() {
        PedroRun run = run(PedroRoute.STRAIGHT);
        for (int i = 1; i < 9; i++) assertNull(run.stopReason(i * 0.1, Pose.zero(), false));
        assertEquals("No forward progress", run.stopReason(STALL_S + 0.01, Pose.zero(), false));
        assertEquals("Control loop interrupted", run(PedroRoute.CURVE).stopReason(
                Constants.MAX_LOOP_GAP_S + 0.01, new Pose(1, 0), false));
    }

    @Test public void rejectsTravelOutsideTheSelectedRoute() {
        assertEquals("Unexpected rotation", run(PedroRoute.STRAIGHT).stopReason(
                0.01, new Pose(0, 0, Math.toRadians(-30)), false));
        assertEquals("Wrong travel direction", run(PedroRoute.CURVE).stopReason(
                0.01, new Pose(-2, 0), false));
        assertEquals("Overshoot", run(PedroRoute.CURVE).stopReason(
                0.01, new Pose(LENGTH_IN + TRAVEL_MARGIN_IN + 1, 0), false));
        Pose midpoint = new Pose(LENGTH_IN / 2, TRAVEL_MARGIN_IN + CURVE_OFFSET_IN / 2);
        assertEquals("Lateral limit", run(PedroRoute.STRAIGHT).stopReason(0.01, midpoint, false));
        assertNull(run(PedroRoute.CURVE).stopReason(0.01, midpoint, false));
    }

    @Test public void rejectsEarlyIdleAndTimesOutEvenWhenProgressing() {
        PedroRun run = run(PedroRoute.STRAIGHT);
        assertEquals("Endpoint outside tolerance", run.stopReason(0.01, new Pose(5, 0), true));
        run = run(PedroRoute.STRAIGHT);
        for (int i = 1; i < 60; i++) assertNull(run.stopReason(i * 0.1, new Pose(i * 0.3, 0), false));
        assertEquals("Timeout", run.stopReason(TIMEOUT_S, new Pose(18, 0), false));
    }

    @Test public void bothRoutesCanFinishWithinTheGuardLimits() {
        for (PedroRoute route : PedroRoute.values()) {
            PedroRun run = run(route);
            for (int i = 0; i < 100; i++) {
                assertNull(run.stopReason(0.02 * i, route.path().get(i / 100.0), false));
            }
            assertEquals("Complete", run.stopReason(2, route.path().endPose(), true));
        }
    }
}
