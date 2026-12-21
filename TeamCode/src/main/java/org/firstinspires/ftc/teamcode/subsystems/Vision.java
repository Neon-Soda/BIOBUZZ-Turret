package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.control.TagCluster;
import org.firstinspires.ftc.teamcode.control.TargetTracker;
import org.firstinspires.ftc.teamcode.control.TargetTracker.Aim;
import org.firstinspires.ftc.teamcode.control.TargetTracker.Cell;

import static org.firstinspires.ftc.teamcode.Constants.Vision.*;

public final class Vision {
    private final TargetTracker tracker = new TargetTracker();
    private final Limelight3A camera;
    private Cell cell;
    private String status = "Select a CELL";
    private Aim aim;

    public Vision(HardwareMap map) {
        camera = map.tryGet(Limelight3A.class, LIMELIGHT);
        if (camera != null) {
            camera.setPollRateHz(POLL_HZ);
            camera.pipelineSwitch(PIPELINE);
            camera.start();
        }
    }

    public void select(int step) {
        Cell[] choices = Cell.values();
        int start = cell == null ? (step > 0 ? -1 : 0) : cell.ordinal();
        cell = choices[(start + choices.length + step) % choices.length];
        clear();
    }

    public void clear() {
        tracker.clear();
        aim = null;
    }

    public Cell cell() { return cell; }

    public Aim update(double now, RobotPose drive, double turretDeg) {
        tracker.sample(now, drive.xMm(), drive.yMm(), drive.headingDeg(), turretDeg);
        aim = null;
        if (camera == null) return lost("Camera not configured");
        if (cell == null) return lost("Select a CELL");
        if (!drive.isReady()) return lost("No Pinpoint pose");
        LLResult result = camera.getLatestResult();
        if (result == null || !result.isValid() || !camera.isConnected()) return lost("No target");
        if (result.getPipelineIndex() != PIPELINE) return lost("Wrong pipeline");

        TagCluster cluster = new TagCluster(cell);
        for (FiducialResult tag : result.getFiducialResults()) {
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            cluster.add(tag.getFiducialId(), p.x, p.y, p.z);
        }
        if (!cluster.usable()) return lost(cluster.count() + "/4 tags | check 3D poses");
        long staleMs = result.getStaleness();
        if (staleMs < 0) return lost("Invalid receipt time");
        double ageS = (staleMs + result.getCaptureLatency() + result.getTargetingLatency()) / 1000.0;
        tracker.observe(result.getTimestamp(), ageS, cluster.rightMm(), cluster.downMm(), cluster.forwardMm());
        aim = tracker.aim();
        status = aim == null ? "Frame stale or no history" : "4/4 tags";
        return aim;
    }

    private Aim lost(String reason) {
        status = reason;
        tracker.invalidate();
        return null;
    }

    public void report(Telemetry t) {
        t.addData("CELL", "%s | %s", cell == null ? "None" : cell.name(), status);
        if (aim != null) {
            t.addData("Vision", "%.0f mm | %+.1f deg | %s",
                    aim.rangeMm, aim.angleDeg, aim.stationary ? "Still" : "Moving");
            t.addData("Tag cluster height", "%.0f mm above floor", aim.heightMm);
        }
    }

    public void stop() { if (camera != null) camera.stop(); }
}
