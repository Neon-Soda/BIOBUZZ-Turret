package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TunerRegistrar;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/** Register the procedures without using the API 26 reflection calls in AutoTune's annotation scanner. */
public final class Tuning {
    private Tuning() {}

    private static Drivetrain drive(HardwareMap map) {
        return new Mecanum(map, PedroConfig.driveConfig());
    }

    private static Localizer pinpoint(HardwareMap map) {
        return new PinpointLocalizer(map, PedroConfig.pinpointConfig());
    }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        add("Mecanum", new MecanumTuner());
        add("Pinpoint", new PinpointTuner(Tuning::drive));
        add("Foresight", new ForesightTuner(Tuning::pinpoint, Tuning::drive));
        add("Tests", new Tests(Tuning::drive, Tuning::pinpoint,
                () -> new Foresight(PedroConfig.foresightConfig())));
    }

    private static void add(String name, Procedure procedure) {
        // The SDK can rebuild its OpMode list while the same app process is running.
        for (TunerRegistrar.RegisteredProcedure installed : TunerRegistrar.getProcedures()) {
            if (installed.procedure.getClass() == procedure.getClass()) return;
        }
        TunerRegistrar.register(name, procedure);
    }
}
