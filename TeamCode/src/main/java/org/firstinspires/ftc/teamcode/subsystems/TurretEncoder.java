package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;

/** Read-only Through Bore input. The turret must face forward at OpMode INIT. */
public final class TurretEncoder {
    private final DcMotorController controller;
    private final int port;
    private final int zero;

    public TurretEncoder(DcMotor driveMotor) {
        controller = driveMotor.getController();
        port = driveMotor.getPortNumber();
        zero = rawTicks();
    }

    private int rawTicks() {
        // DcMotor.getCurrentPosition() would apply the drive wheel's direction.
        return controller.getMotorCurrentPosition(port);
    }

    public int deltaTicks() {
        return rawTicks() - zero;
    }
}
