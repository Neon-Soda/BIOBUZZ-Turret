package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.tuning.autotune.TunerRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.pedro.Tuning;
import org.junit.Test;

import static org.junit.Assert.*;

public class TuningTest {
    @Test public void registrationIsDiscoverableAndIdempotentWithoutHardware() throws Exception {
        assertTrue(Tuning.class.getMethod("register", OpModeManager.class)
                .isAnnotationPresent(OpModeRegistrar.class));
        TunerRegistrar.deregisterAll();
        try {
            Tuning.register(null);
            Tuning.register(null);
            String[] names = {"Mecanum", "Pinpoint", "Foresight", "Tests"};
            assertEquals(names.length, TunerRegistrar.getProcedures().size());
            for (int i = 0; i < names.length; i++) {
                assertEquals(names[i], TunerRegistrar.getProcedures().get(i).name);
            }
        } finally {
            TunerRegistrar.deregisterAll();
        }
    }

    @Test public void halfTurnRecoversTheTwoSignedPodOffsets() {
        // With correction disabled, the virtual measurement point moves to its opposite side.
        double mm = Constants.Pedro.MM_PER_INCH;
        Pose measured = new Pose(-2 * Constants.Drive.Y_POD_FORWARD_MM / mm,
                -2 * Constants.Drive.X_POD_LEFT_MM / mm, Math.PI);
        Vector2D offset = AutoOffsets.turnOffset(measured);
        assertEquals(Constants.Drive.Y_POD_FORWARD_MM, offset.x() * mm, 1e-6);
        assertEquals(Constants.Drive.X_POD_LEFT_MM, offset.y() * mm, 1e-6);
    }

    @Test(expected = IllegalStateException.class)
    public void incompleteManualTurnIsRejected() {
        AutoOffsets.turnOffset(new Pose(0, 0, Math.toRadians(15)));
    }
}
