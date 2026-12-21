package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.ShotCalculator.Shot;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.Constants.Shooter.*;
import static org.junit.Assert.*;

public class HoodTest {
    private final List<Double> commands = new ArrayList<>();

    private Hood start() {
        Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[] {Servo.class}, (device, method, args) -> {
                    assertEquals("setPosition", method.getName());
                    commands.add((double) args[0]);
                    return null;
                });
        return new Hood(servo);
    }

    @Test public void initCommandsDownOnceAndEachNewRunResetsTheHood() {
        Hood hood = start();
        assertEquals(1, commands.size());
        assertEquals(HOOD_DOWN, commands.get(0), 0);
        hood.command(0.1, HOOD_DOWN);
        assertEquals(1, commands.size());
        hood.command(1, HOOD_UP);
        assertEquals(HOOD_UP, hood.position(), 0);
        start();
        assertEquals(3, commands.size());
        assertEquals(HOOD_DOWN, commands.get(2), 0);
    }

    @Test public void servoLimitsApplyToAdjustmentsAndDirectCommands() {
        Hood hood = start();
        assertEquals(HOOD_UP, Hood.adjust(HOOD_DOWN, 1000), 0);
        assertEquals(HOOD_DOWN, Hood.adjust(HOOD_UP, -1000), 0);
        assertEquals(HOOD_TRAVEL, Math.abs(HOOD_UP - HOOD_DOWN), 1e-9);
        hood.command(1, 1.5);
        assertEquals(HOOD_MAX, hood.position(), 0);
        hood.command(2, -1);
        assertEquals(HOOD_MIN, hood.position(), 0);
        hood.command(3, Double.NaN);
        assertEquals(HOOD_MIN, hood.position(), 0);
        assertFalse(new Shot(MANUAL_RPM, HOOD_MAX + 0.01).valid());
        assertFalse(new Shot(MANUAL_RPM, HOOD_MIN - 0.01).valid());
    }

    @Test public void settleTimerStartsAtInitAndRestartsOnlyAfterMovement() {
        Hood hood = start();
        assertFalse(hood.settled(0));
        assertTrue(hood.settled(HOOD_SETTLE_S));
        hood.command(1, MANUAL_HOOD);
        assertFalse(hood.settled(1));
        hood.command(1.2, MANUAL_HOOD + HOOD_DEADBAND / 2);
        assertTrue(hood.settled(1 + HOOD_SETTLE_S + 0.01));
    }
}
