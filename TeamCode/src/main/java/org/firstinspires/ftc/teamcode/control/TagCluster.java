package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.Constants.Vision.MAX_CLUSTER_SPREAD_MM;

/** Accumulates unique positions from one BIOBUZZ CELL in a single camera frame. */
public final class TagCluster {
    private final int firstId;
    private final double[][] points = new double[4][];
    private int count;
    private boolean consistent = true;
    private double right, down, forward;

    public TagCluster(TargetTracker.Cell cell) { firstId = cell.firstId; }

    public void add(int id, double x, double y, double z) {
        int index = id - firstId;
        if (index < 0 || index >= points.length || points[index] != null) return;
        if (!(z > 0) || !Double.isFinite(x + y + z)) return;
        for (double[] p : points) {
            if (p != null && Math.hypot(Math.hypot(x - p[0], y - p[1]), z - p[2])
                    > MAX_CLUSTER_SPREAD_MM) consistent = false;
        }
        points[index] = new double[]{x, y, z};
        count++;
        right += x;
        down += y;
        forward += z;
    }

    public int count() { return count; }
    public boolean usable() { return consistent && count == points.length; }
    public double rightMm() { return right / count; }
    public double downMm() { return down / count; }
    public double forwardMm() { return forward / count; }
}
