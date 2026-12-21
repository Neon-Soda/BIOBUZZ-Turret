# BIOBUZZ Turret

FTC Robot Controller 12.0 for a mecanum robot with a rotating Limelight 3A, a paired-servo turret and two encoder-controlled shooter motors. All team code lives in [TeamCode](TeamCode/src/main/java/org/firstinspires/ftc/teamcode). Edit [Constants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Constants.java) for hardware names, gear ratios, directions, travel limits, odometry offsets and manual presets. Calibrate automatic shots in the `SHOTS` table in [control/ShotCalculator.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/ShotCalculator.java).

**First run** — Read the [wiring and commissioning guide](docs/Commissioning.md) before powering the mechanisms. Configure `turretA` and `turretB` as **Continuous Rotation Servo** on Control Hub servo ports 0 and 2. Both SWYFT Torque servos can run at full speed. Bench-check neutral and direction with both output gears disengaged. The supplied travel limits, positional servo settings and shots are provisional. The ball gate stays closed in TeleOp until you set `Constants.Shooter.FEED_ENABLED` to `true` and rebuild. Arming still allows actuator movement and full flywheel spin-up. Test without balls first.

| Driver Station OpMode | Purpose |
| --- | --- |
| BIOBUZZ Servo Setup | Test the five **uncoupled positional servos** one at a time. Both turret outputs stay off. Check turret counts by hand against a separate INIT reference. |
| BIOBUZZ TeleOp | Capture turret zero and lower the hood at INIT. Enable the remaining mechanisms separately after START. |
| BIOBUZZ Drive Test | TeleOp for the four drive motors only. Gamepad 1 controls the robot at up to 30% power without Pinpoint. |
| BIOBUZZ Straight Auto | Autonomous straight-line check. Wait for Pinpoint READY and clear the path before START. Defaults to 500 mm forward at up to 25% power. |
| BIOBUZZ Pedro Auto | Lower the hood at INIT if configured. Select a straight or curved 24-inch path at up to 25% wheel power. |

## Build locally

On this Windows machine, open PowerShell in the project folder and run the following command. It uses the installed WPILib 2026 JDK 17, the project-local Android SDK and cached Gradle dependencies.

```powershell
.\build-local.bat --offline
```

Use `.\build-local.bat` without the offline option when new dependencies are needed. The script sets paths for its own process. A successful build produces the [debug controller APK](TeamCode/build/outputs/apk/debug/TeamCode-debug.apk) and [unit test report](TeamCode/build/reports/tests/testDebugUnitTest/index.html). Building does not install the app on a Hub.

For another computer, open the project root in Android Studio with JDK 17, Android platform 30 and Build Tools 35.0.0. Let Android Studio create that computer's `local.properties`. Run `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`. See the [official SDK release](https://github.com/FIRST-Tech-Challenge/FtcRobotController/releases/tag/v12.0) and [upstream notes](FTC-SDK-README.md) for SDK requirements.

## Drive and operate

### Manual drive test

Choose **TeleOp → BIOBUZZ Drive Test**, assign gamepad 1 and center both sticks. Press INIT, then START. Use the left stick for forward, reverse and strafe, and the right stick to turn. Release the sticks to stop. D-pad down ends the test. The four motors use robot-relative control with `Constants.Drive.SLOW_SCALE`. The test skips Pinpoint, camera and mechanisms.

Check **Sticks** for gamepad input and **Wheel commands** for the power sent to each motor. With the default settings, full forward gives LY −1.00 and all four commands +0.30. These commands do not measure actual wheel motion.

### Full robot

**The hood can move as soon as you press INIT.** In `Constants.Shooter`, set `HOOD_DOWN` to the verified lowered servo position (provisional 0.36) and `HOOD_UP` to the raised position (provisional 0.64). The 0.28 span is in normalized servo units. Check clearance before coupling the hood. TeleOp and Pedro Auto issue the down command once per INIT. The Drive Test and Servo Setup leave it alone at INIT.

**Before every TeleOp INIT**, align the shooter with the intake centerline while power is off. TeleOp records the current turret count as zero once during INIT. There is no powered homing or motor encoder reset. If the turret was misaligned, stop, power down, realign and repeat INIT.

Keep the robot still during INIT for Pinpoint calibration. Use D-pad left/right on either gamepad to select a CELL. No vision target is selected by default. After START, hold Y and D-pad up together with the mechanism controls released to enable the paired turret servos, arm servos, ramp and gate.

**Encoder wiring** — Control Hub Encoder 0 beside `frontLeft` reads the REV Through Bore V1 on the turret. The chassis runs open loop with Pinpoint odometry. Expansion Hub Encoder 0 reads the `transfer` motor's own encoder. Compare target and measured transfer roller RPM on telemetry.

| Gamepad 1 | Action |
| --- | --- |
| Left stick / right stick X | Drive and strafe / rotate. Hold the left stick button for slow drive. |
| X / Y | Toggle field or robot drive / reset the driver field heading. A Pinpoint fault blocks field drive. Press X for robot drive. |
| Y + D-pad up | Enable mechanisms after START. The turret keeps its INIT zero. |
| D-pad down | Stop drive, rollers and shooter, close an active gate and disable turret PWM. Latched until restart. |
| LB / right stick button | Toggle the paired intake arms / toggle the independent flower ramp. |
| Hold LT / hold RB | Deploy and collect / deploy and reverse. Release to restore the arm toggle. Reverse takes priority. |
| D-pad left/right | Jog the turret counterclockwise/clockwise outside vision mode. Jogging stops at the configured limits. Verify a small movement after arming each run. |
| Hold A | Track the chosen CELL, set hood and spin up when a valid shot is available. |
| Hold RT | Track and request repeated gated shots. Release to cancel. |
| Hold B / B + RT | Spin up the manual preset at the current turret goal / request manual shots. The operator is responsible for aim and a stationary robot in manual mode. |

| Gamepad 2 | Action |
| --- | --- |
| D-pad left/right | Change CELL during INIT or TeleOp. Check the displayed color and side. |
| Y / A | Increase / decrease manual wheel speed by 50 RPM. |
| D-pad up/down | Increase / decrease the manual hood command by 0.005. |

A trigger held through a change of target or firing mode must be released before the new selection can fire. Tuning changes last for the current run. Save manual presets in `Constants.Shooter` and measured range, RPM and hood values in `ShotCalculator.SHOTS`. The hood command uses a settle timer because the described mechanism has no hood sensor.

### Tracking near the turret limits

Jog the selected CELL into view before holding A or RT. The turret does not search for an unseen target. Tracking selects the nearest equivalent angle within the independent limits in `Constants.Turret`. The provisional range is −180° right to +180° left from the forward INIT position. Verify cable slack, clearance and stopping distance in both directions before use.

**A small change in bearing can cause a long sweep.** If tracking crosses a limit, the turret can rewind through center under encoder control even while the CELL is out of view. Release both A and RT to cancel tracking. Automatic feeding requires a fresh target and a settled turret angle after the rewind.

## Code guide

- [RobotContainer](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotContainer.java) owns hardware and maps the FRC-style controls. [Superstructure](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Superstructure.java) resolves one goal per loop and owns the gate decision.
- [Subsystems](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems) wrap SDK hardware. [Control logic](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control) handles drive math, time-aligned camera transforms, interpolation, turret commands and feed timing. [Tests](TeamCode/src/test/java/org/firstinspires/ftc/teamcode/control) exercise these calculations on the JVM.
- [CAD evidence](docs/CAD.md) identifies each transmission stage and the parts that need physical confirmation. [Commissioning](docs/Commissioning.md) covers port assignments, Limelight, calibration and fault checks.

## Pedro Pathing 3

The project includes Pedro REV Hub 3.0.2, Foresight and AutoTune 1.0.3. Follow the [tuning guide](docs/PedroTuning.md) first. The supplied dynamics are estimates. **AutoTune contains full-power procedures** that have separate limits from the short autonomous routes.

1. Select **BIOBUZZ Pedro Auto** and keep the robot still through INIT. The Pinpoint resets here. The robot's position is the origin, the intake points along +X and left is +Y.
2. Use gamepad 1 D-pad **left** for the straight path (default) or **right** for the curve. Wait for READY and verify the pose is near zero. Clear the entire route including the robot footprint and space for braking.
3. START runs one pass. Press **B** to abort or use Driver Station STOP. The controller checks the pose, wheel commands, heading, forward progress, travel limits, loop timing and timeout. Read the final status and measure the actual stopping point.

### Edit the examples

Use [Pedro Visualizer](https://visualizer.pedropathing.com/) to lay out the paths. To preview both in the middle of the field, choose the following absolute coordinates and a constant heading of 0°. All entries are in inches.

| INIT selection | Start | Control point | End | Expected midpoint |
| --- | --- | --- | --- | --- |
| Straight | (60, 72) | None | (84, 72) | (72, 72) |
| Curve | (60, 72) | (72, 80) | (84, 72) | (72, 76) |

The [robot routes](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/PedroRoute.java) subtract the example field origin by using the corresponding local points (0, 0), (12, 8) and (24, 0). The curve's control point sets the shape. The chassis travels 4 inches left at the midpoint and returns to the centerline. Edit `Constants.Pedro` for route length, lateral offset, wheel cap and test limits. The web editor does not sync changes to the APK.

For a match routine, build new paths separately. [PedroRun](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/PedroRun.java) assumes forward-only travel and constant heading for these examples. [PedroDrive](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/PedroDrive.java) owns the four wheels and Pinpoint in this OpMode. Its `RobotPose` interface supplies millimeters and degrees to the existing vision and mechanism code. Call `update()` once per loop and `stop()` on every exit. Avoid constructing a second drive or resetting the same Pinpoint. No competition starting pose or scoring sequence has been assumed.
