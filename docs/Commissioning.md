# Wiring and commissioning

Use the intake as forward. Positive X is forward, positive Y is left and positive heading or turret angle is counterclockwise from above. The shared robot pose uses millimeters and degrees. [Pedro and AutoTune](PedroTuning.md) use inches and radians for their internal poses. Both modes use the same millimeter pod offsets. Check the [CAD calculations](CAD.md) against the installed robot and update [Constants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Constants.java).

## Hub configuration

The program looks up devices by name. Check the names and port assignments on the Driver Station before enabling. The two Hubs use **Encoder 0** for different sensors.

| Hub | Motor port | Exact name | Motor power | Matching encoder socket |
| --- | ---: | --- | --- | --- |
| Control | 0 | `frontLeft` | goBILDA 5203, 19.2:1 | **REV Through Bore V1 on turret** |
| Control | 1 | `frontRight` | goBILDA 5203, 19.2:1 | Optional drive encoder |
| Control | 2 | `backLeft` | goBILDA 5203, 19.2:1 | Optional drive encoder |
| Control | 3 | `backRight` | goBILDA 5203, 19.2:1 | Optional drive encoder |
| Expansion | 0 | `transfer` | goBILDA 5000, right-side transfer | **Transfer motor encoder** |
| Expansion | 1 | `intake` | goBILDA 5000, left-side intake | Intake motor encoder |
| Expansion | 2 | `shooterA` | goBILDA 5000, upper 20T belt motor | Upper motor encoder |
| Expansion | 3 | `shooterB` | goBILDA 5000, lower geared motor | Lower motor encoder |

Use the SDK's GoBILDA 5202/3/4 series profile for the drive. For the bare 5000 motors use a matching motor profile if available, or the goBILDA series profile with consistent direction checks. The software sends raw ticks per second to the Hub using 28 counts per bare motor revolution. Verify that assumption with a measured revolution. The rollers and turret use independent external reductions. See the [5000 motor](https://www.gobilda.com/5000-series-12vdc-motor/) and [28-count 5000 family specification](https://www.gobilda.com/5000-series-12vdc-motor-with-8mm-rex-pinion-shaft/).

**Control Hub.** Keep the `frontLeft` motor power cable in Motor 0 and leave its wheel encoder unplugged. Connect the turret's [REV Through Bore V1](https://www.revrobotics.com/rev-11-1271/) via its [FTC quadrature cable](https://docs.revrobotics.com/rev-crossover-products/sensors/tbe/v1) to Encoder 0. The turret reads raw controller counts, independent of the drive motor's direction setting. All four drive motors run open loop. Pinpoint supplies the chassis pose. Do not add a ninth motor or reset the shared encoder channel.

**Expansion Hub.** Connect each motor's own encoder to the matching socket. The intake, transfer and both shooter motors use `RUN_USING_ENCODER`. Transfer commands are in main roller RPM. Collection uses `TRANSFER_RPM`, feeding uses `FEED_RPM`, ejection reverses the collection speed scaled by `REVERSE_SCALE`, and stopping commands zero RPM. Telemetry shows target and measured roller RPM using the reduction in `Constants.BallPath`.

| Hub | Servo port | Exact name | Driver Station type | Hardware |
| --- | ---: | --- | --- | --- |
| Control | 0 | `turretA` | **Continuous Rotation Servo** | SWYFT Torque |
| Control | 2 | `turretB` | **Continuous Rotation Servo** | SWYFT Torque |
| Control | 4 | `hood` | Servo (positional) | SWYFT Torque |
| Expansion | 0 | `intakeArmLeft` | Servo (positional) | goBILDA Speed |
| Expansion | 2 | `intakeArmRight` | Servo (positional) | goBILDA Speed |
| Expansion | 4 | `rampArm` | Servo (positional) | goBILDA Torque |
| Expansion | 5 | `gate` | Servo (positional) | Axon Max ball stop |

Both turret servos are already programmed for continuous rotation. The software uses `CRServoImplEx` with a 500–2500 µs range and 1500 µs neutral. [SWYFT specifies full-speed continuous rotation for the Torque model](https://swyftrobotics.com/electrical/swyft-servos). A small command can still produce full speed. The controller commands direction or neutral and uses isolated short pulses near the target, with the REV encoder providing angle feedback.

The five positional channels use their configured servo ranges. The port plan separates each mechanically coupled pair. Verify servo current requirements against the [REV shared port and Hub limits](https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics) before loading the mechanisms.

| Connection | Exact name | Setup |
| --- | --- | --- |
| Control Hub I²C bus 1 | `pinpoint` | goBILDA Pinpoint V2. Connect the forward-travel 4-Bar pod to X and the sideways-travel pod to Y on the Pinpoint. |
| Control Hub USB | `limelight` | Limelight 3A. Configure it as a top-level device and set pipeline 0 as described below. |

## First power-up

1. **Remove game pieces and uncouple the servos.** With power off, remove arms or links and disengage both turret servo gears before testing individual outputs. Keep the robot supported and the wheel path clear. Have the Driver Station STOP control available.
2. **Check the five positional servos.** Point the shooter forward. Select `BIOBUZZ Servo Setup`, release gamepad 1 RB, then press INIT and START. Both turret channels stay off. D-pad left/right selects a channel. The hood starts at `HOOD_DOWN` and stays between the two configured endpoints. The arms, ramp and gate start at 0.500 and allow 0.100–0.900. Hold RB to command the selected position. Tap D-pad up/down for steps of 0.005. Releasing RB, switching channels or stopping disables the active PWM. Record values manually.
3. **Verify the encoder with the turret free.** If `frontLeft` is configured, Servo Setup records a separate measurement reference at INIT. Release RB and turn the uncoupled turret gently about 30° to the left by hand. Expect about 1,743 counts of change and +30° on telemetry. Repeat to the right and expect −30° from center. Correct `ENCODER_SIGN` if needed. Stop if counts are missing or inconsistent.
4. **Bench-test the continuous servos separately from Servo Setup.** Keep both output gears disengaged. Use a compatible servo tester to check that each shaft stops at 1500 µs and turns in the expected direction on each side of neutral. Verify `SIGN_A` and `SIGN_B` so both shafts drive the shared pinion together in both directions. Correct drift or opposing rotation before coupling.
5. **Set independent travel limits.** With power off, inspect the turret sweep, frame clearance and cable slack in both directions. Angles are unwrapped from the forward INIT zero. Viewed from above, `Constants.Turret.NEGATIVE_LIMIT_DEG` is clockwise/right (provisional −180°) and `POSITIVE_LIMIT_DEG` is counterclockwise/left (provisional +180°). Start with each limit well inside the verified free travel and rebuild. Leave room for run-on after the controller commands neutral.
6. **Fit the linkages with power off.** Engage both turret gears and match the intake pair at the same physical height. Confirm gate closed/open and ramp up/down. Use small changes within verified physical stops. Confirm the hood range separately. Stop immediately if either paired mechanism binds, buzzes under load or moves against its partner.
7. **Check drive and tracking.** Support the chassis with all four wheels clear. Select TeleOp → `BIOBUZZ Drive Test` for manual testing. Center gamepad 1, press INIT and START, then use the left stick for translation and the right stick for turning. Check the displayed stick inputs, wheel commands and wheel directions. D-pad down ends the test. This mode needs only the four drive motors.

   For the separate `BIOBUZZ Straight Auto` test, put the robot on the floor and clear the path. INIT resets Pinpoint. Keep still until READY. Check that moving forward increases X, moving left increases Y and turning left increases yaw. Rotate about the wheel midpoint to check drift. Tune the two pod offsets under load. START commands automatic forward travel. The run ends on distance, fault, wrong direction, excessive heading or lateral error, stall or timeout.
8. **Enable mechanisms without balls.** With power off, aim the shooter along the intake centerline **before every TeleOp INIT**. TeleOp saves the current count as software zero once during INIT, without powered homing or resetting a motor encoder. Press START, then hold Y + D-pad up with the mechanism controls released. This enables the mechanisms and preserves the INIT reference. The turret, gate, ramp and arms can move immediately. Jog a few degrees left and right and compare measured and requested angles. A small verified movement is required each run. Measure actual run-on in both directions and check the stopping margin before extending either jog limit.
9. **Check the rollers.** Try LT and RB briefly and check both roller directions. Compare the transfer's measured RPM with its target during collection, ejection and stop. Count the transfer intermediate pulley teeth to confirm the inferred 60T stage.
10. **Check the linked shooter motors.** Confirm the two 48T gears counter-rotate without fighting before applying load. Check each motor's direction with the gear train separated if uncertain. With the mechanism correctly assembled, hold B briefly. Both measured wheel RPM values must rise toward the same positive setpoint. Release B to stop. Bad feedback on either channel blocks feeding and a persistent low speed trips a latched stop. Check hood motion, stop controls and gate position before adding balls.

## Hood startup and travel

Set `Constants.Shooter.HOOD_DOWN` to the lowered servo position and `HOOD_UP` to the raised position. The initial pair is 0.36 and 0.64, a span of 0.28 normalized servo units. Leave clearance at both mechanical stops. Verify the horn alignment with the linkage disconnected first. Check both endpoints under load before enabling feed.

TeleOp and Pedro Auto command the lowered position once at INIT, before START or mechanism arming. Pedro Auto skips this step if the hood is absent. Powering the Hub alone does not execute the OpMode. There is no hood feedback sensor. Telemetry shows the command and cannot confirm the physical angle.

Manual adjustments and Servo Setup stop at the same endpoints. Shot-table entries outside the interval are rejected. The manual preset stays at `MANUAL_HOOD` until requested with B. Releasing a shot request leaves the hood at its last command. If either endpoint changes, recheck the manual preset and all rows of `ShotCalculator.SHOTS`.

## Tracking and rewinding

Jogging stops at each configured limit. Tracking picks the nearest equivalent target angle within the limits. For example, with the provisional limits, a bearing change from +179° to +181° requires moving to −179°. This can produce a 358° clockwise sweep through center. Verify the entire path before trying this transition.

The new bearing must stay across the boundary for `WRAP_CONFIRM_S` (180 ms by default). This exceeds the lifetime of a single frame. During a committed rewind the Through Bore guides the turret to the stored angle even if the CELL leaves the camera view. Release both A and RT to cancel tracking. A CELL change or invalid Pinpoint pose cancels the previous sweep. A timeout, missing encoder progress, implausible motion or overtravel latches a stop.

Once the turret settles, the controller discards observations taken during the sweep. Automatic feeding requires a new exposure and a fresh readiness check. A CELL initially outside the camera view requires a manual jog to acquire it. A travel window narrower than 360° can leave some bearings unreachable. In that case the controller holds position and blocks automatic feed.

The controller predicts run-on from the measured speed and `BRAKE_LEAD_S`. Within `FINE_ZONE_DEG` it commands a short burst, returns to neutral and waits for `SETTLE_S` before correcting again. `PULSE_S` is a request timed by the OpMode loop. Hub refresh timing, loop delays and inertia affect the actual motion. Compare measured angle, goal and CR output on telemetry. Tune the lead and pulse parameters on the loaded mechanism well away from the stops. If the smallest repeatable burst exceeds the allowed aiming error, verify the hardware can meet the required precision before enabling feed.

## Limelight and shot tuning

1. In the [Limelight AprilTag pipeline](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags) select pipeline 0, AprilTag Classic 36h11, tag size **82.55 mm** (3.25 in), and enable per-target 3D poses. Allow at least four detections from the selected CELL. Check that the live image is upright. Keep the [CAD geometry](CAD.md#turret-mounted-limelight-3a) in `Constants.Vision` fixed during tuning. The camera rotates with the turret.
2. Use the [BIOBUZZ manual, sections 9.6 and 9.9](https://ftc-resources.firstinspires.org/ftc/game/manual/) to identify the four-tag groups. `RED_FAR` uses 30–33, `RED_AUDIENCE` 34–37, `BLUE_AUDIENCE` 38–41 and `BLUE_FAR` 42–45. FAR means opposite the audience. The driver selects the intended CELL and checks that it is facing up. The program does not infer the HIVE tilt state.
3. During INIT, look for `4/4 tags`. In TeleOp jog toward the desired target if it is outside the image, then hold A. Check that a target to the left increases the turret angle. With the chassis stationary, check that the reported range to a fixed CELL stays consistent as the turret turns. Verify visibility at both ends of the usable range.
4. The software averages the four distinct [camera-space positions](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems) on the selected CELL as the aiming reference. It applies the lens offsets, attitude, turret encoder and Pinpoint pose interpolated at estimated image time. It then computes the bearing and horizontal distance from the current pivot. Repeated polls cannot extend a frame's lifetime. Missing tags, stale data, invalid Pinpoint, travel limits or an out-of-table range block automatic feeding. A moving robot may track, but automatic release requires a stationary chassis.
5. Keep `FEED_ENABLED = false` through dry checks. After validating the gate, hood, turret, shooter directions, encoder readings and travel, enable feeding in `Constants.Shooter`, rebuild and use a controlled practice area for single-ball trials. Start with manual B + a short RT request. Release RT between trials. Gamepad 2 adjusts RPM and hood. Record consistent results by measured range, ball type and mechanism setup. The supplied table is illustrative and makes no distinction between game pieces.
6. Fill `SHOTS` in [control/ShotCalculator.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/ShotCalculator.java) with measured horizontal pivot-to-cluster distance in millimeters, **output wheel RPM** and normalized hood command. Sort rows by strictly increasing distance. Remove untested distances. Tune `AIM_TRIM_DEG` for a consistent lateral bias. Validate each row and the interpolated midpoints. Check that obscuring the camera during a vision request closes the gate and stops feed. Manual mode deliberately bypasses vision, range and chassis-motion checks.

The gate opens only while an active request remains qualified. Both wheel velocities, verified encoder motion, alignment and hood settling must agree for 150 ms before a 200 ms command. The gate then closes for recovery. There is no ball sensor, so a pulse does not guarantee exactly one ball. D-pad down latches a stop in TeleOp. Use Driver Station STOP, power down, correct any fault and align the turret forward before the next INIT.
