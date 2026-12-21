package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.FeedControl;
import org.firstinspires.ftc.teamcode.control.ShotCalculator;
import org.firstinspires.ftc.teamcode.control.ShotCalculator.Shot;
import org.firstinspires.ftc.teamcode.control.TargetTracker.Aim;
import org.firstinspires.ftc.teamcode.control.TargetTracker.Cell;
import org.firstinspires.ftc.teamcode.control.TurretPlanner;
import org.firstinspires.ftc.teamcode.subsystems.BallPath;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.RobotPose;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;
import static org.firstinspires.ftc.teamcode.Constants.Turret.*;
import static org.firstinspires.ftc.teamcode.control.ShotCalculator.clip;
import static org.firstinspires.ftc.teamcode.control.TurretLimits.LIMITS;

/** Coordinates one set of outputs per loop. Only this class can request an open gate. */
public final class Superstructure {
    public enum Goal { IDLE, COLLECT, REVERSE, TRACK, MANUAL }
    private enum Status {
        IDLE, WAITING_FOR_VISION, WRAPPING, OUTSIDE_SHOT_TABLE, STOP_CHASSIS,
        JOG_TO_VERIFY_ENCODER, ALIGNING_TURRET, WAITING_FOR_WHEELS, SETTLING_HOOD,
        RELEASE_TRIGGER, READY
    }

    private final BallPath path;
    private final Shooter shooter;
    private final Turret turret;
    private final Vision vision;
    private final FeedControl feed = new FeedControl();
    private final TurretPlanner planner = new TurretPlanner();

    private boolean armed;
    private double previousTime;
    private double manualRpm = MANUAL_RPM, manualHood = MANUAL_HOOD;
    private Goal previousGoal = Goal.IDLE;
    private Cell previousCell;
    private Status readiness = Status.IDLE;
    private boolean held, releaseRequired;
    private String fault;

    public Superstructure(HardwareMap map) {
        path = new BallPath(map);
        shooter = new Shooter(map);
        turret = new Turret(map);
        vision = new Vision(map);
    }

    public void selectCell(int step) { vision.select(step); }

    public void arm(double now) {
        if (armed || fault != null) return;
        vision.clear();
        previousTime = now;
        armed = true;
    }

    public void adjustManual(int rpmSteps, int hoodSteps) {
        manualRpm = clip(manualRpm + rpmSteps * RPM_STEP, MIN_MANUAL_RPM, MAX_RPM);
        manualHood = Hood.adjust(manualHood, hoodSteps);
    }

    public void update(double now, RobotPose drive, Goal goal, boolean fire, double jog,
                       boolean armsDown, boolean rampDown) {
        if (fault != null) return;
        turret.read();
        if (!armed) {
            vision.update(now, drive, turret.angle());
            return;
        }
        double dt = now - previousTime;
        previousTime = now;
        if (dt < 0 || dt > Constants.MAX_LOOP_GAP_S) {
            disable("Control loop interrupted");
            return;
        }

        Aim aim = vision.update(now, drive, turret.angle());
        boolean auto = goal == Goal.TRACK;
        boolean changed = goal != previousGoal || (auto && vision.cell() != previousCell);
        // An existing trigger hold cannot authorize a different target or firing mode.
        if (!fire) releaseRequired = false;
        else if ((changed && held) || goal == Goal.REVERSE) releaseRequired = true;
        held = fire;
        previousGoal = goal;
        previousCell = vision.cell();

        // TODO(robot) Check the 50 ms jog time cap prevents a target jump during slow control loops.
        planner.update(now, turret.angle(), turret.aligned(), auto, changed, drive.isReady(),
                aim == null ? Double.NaN : aim.angleDeg, jog * JOG_DEG_PER_S * Math.min(dt, 0.05));
        if (planner.state() == TurretPlanner.State.TIMED_OUT) {
            disable("Turret rewind timed out");
            return;
        }
        // Discard frames and pose samples from the sweep. Only a new exposure can authorize feed.
        if (planner.state() == TurretPlanner.State.REACQUIRE) vision.clear();
        boolean locked = planner.state() == TurretPlanner.State.TRACK && aim != null;
        turret.command(now, dt, planner.goal());
        if (turret.fault()) {
            disable(turret.faultReason());
            return;
        }

        Shot shot = null;
        if (locked) shot = ShotCalculator.forRange(aim.rangeMm);
        else if (goal == Goal.MANUAL) shot = new Shot(manualRpm, manualHood);
        shooter.command(now, shot);
        if (shooter.fault()) {
            disable("Check shooter direction and both encoders");
            return;
        }

        if (releaseRequired) readiness = Status.RELEASE_TRIGGER;
        else if (planner.state() == TurretPlanner.State.WRAPPING
                || planner.state() == TurretPlanner.State.CONFIRM_WRAP) readiness = Status.WRAPPING;
        else if (auto && !locked) readiness = Status.WAITING_FOR_VISION;
        else if (auto && shot == null) readiness = Status.OUTSIDE_SHOT_TABLE;
        else if (shot == null) readiness = Status.IDLE;
        else if (auto && !aim.stationary) readiness = Status.STOP_CHASSIS;
        else if (!turret.motionVerified()) readiness = Status.JOG_TO_VERIFY_ENCODER;
        else if (!turret.aligned() || jog != 0) readiness = Status.ALIGNING_TURRET;
        else if (!shooter.atSpeed()) readiness = Status.WAITING_FOR_WHEELS;
        else if (!shooter.hoodReady(now)) readiness = Status.SETTLING_HOOD;
        else readiness = Status.READY;

        boolean open = feed.update(now, FEED_ENABLED && fire && !changed, readiness == Status.READY);
        BallPath.Mode mode = BallPath.Mode.IDLE;
        if (open) mode = BallPath.Mode.FEED;
        else if (goal == Goal.REVERSE) mode = BallPath.Mode.REVERSE;
        else if (goal == Goal.COLLECT) mode = BallPath.Mode.COLLECT;
        path.command(now, mode, armsDown, rampDown);
    }

    public boolean armed() { return armed; }
    public boolean faulted() { return fault != null; }

    public void disable(String reason) {
        fault = reason;
        armed = false;
        turret.disable();
        path.stop();
        shooter.stop();
    }

    public void stop() {
        disable("Stopped");
        vision.stop();
    }

    public void report(Telemetry t) {
        if (fault != null) {
            t.addData("STOPPED", fault);
            t.addLine("Correct the fault and restart the OpMode.");
            return;
        }
        vision.report(t);
        t.addData("Turret limits", "%+.1f to %+.1f deg", LIMITS.minDeg, LIMITS.maxDeg);
        t.addData("Hood command", "%.3f | down %.3f | up %.3f", shooter.hood(), HOOD_DOWN, HOOD_UP);
        if (!armed) {
            t.addData("Turret", "%+.1f deg | Zero captured at INIT", turret.angle());
            t.addLine("If the turret was off-center at INIT, stop and realign before restarting.");
            t.addLine("Drive only. After START, Y + D-pad up enables mechanisms.");
            return;
        }
        t.addData("Goal", "%s | %s", previousGoal, readiness);
        t.addData("Turret", "%+.1f / %+.1f deg | %s", turret.angle(), turret.goal(),
                turret.motionVerified() ? "Encoder moved" : "Jog to verify");
        t.addData("Turret control", "%s | CR %+.0f", planner.state(), turret.power());
        t.addData("Wheel RPM", "A %.0f | B %.0f | target %.0f", shooter.rpmA(), shooter.rpmB(), shooter.target());
        t.addData("Transfer RPM", "%.0f | target %.0f", path.transferRpm(), path.transferTargetRpm());
        t.addData("Manual preset", "%.0f RPM | hood %.3f", manualRpm, manualHood);
        t.addData("Gate", FEED_ENABLED ? feed.state().name() : "Locked in Constants.Shooter");
    }
}
