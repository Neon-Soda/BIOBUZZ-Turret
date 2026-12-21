package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;
import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.control.TargetTracker.Cell.*;

public class TagClusterTest {
    @Test public void requiresFourUniqueIdsFromOneChosenCell() {
        TagCluster cluster = new TagCluster(BLUE_FAR);
        cluster.add(41, 0, 0, 900);
        cluster.add(42, -50, 0, 900);
        cluster.add(43, 50, 0, 900);
        cluster.add(44, -50, -100, 1000);
        cluster.add(44, 10, 10, 10);
        cluster.add(45, 0, 0, 0);
        assertEquals(3, cluster.count());
        assertFalse(cluster.usable());
        cluster.add(45, 50, -100, 1000);
        assertTrue(cluster.usable());
        assertEquals(0, cluster.rightMm(), 1e-6);
        assertEquals(-50, cluster.downMm(), 1e-6);
        assertEquals(950, cluster.forwardMm(), 1e-6);
    }

    @Test public void rejectsInconsistentDepthAndInvalidCameraCoordinates() {
        TagCluster cluster = new TagCluster(RED_AUDIENCE);
        cluster.add(34, Double.NaN, 40, 600);
        assertEquals(0, cluster.count());
        for (int i = 34; i <= 36; i++) cluster.add(i, 10, 20, 600);
        cluster.add(37, 10, 20, 1600);
        assertFalse(cluster.usable());
    }
}
