# Pedro tuning on BIOBUZZ

**AutoTune can drive at full power.** The power cap and timeout in the team's Pedro autonomous routine apply only to that routine. Remove game pieces, secure the turret and arms, clear space on every side and have an operator ready at the Driver Station Stop control. The TeleOp emergency button has no effect in these tests.

## Connect

1. Verify the [Hub wiring](Commissioning.md) and install the rebuilt Robot Controller APK. Stop any active OpMode. Keep the chassis still while Pinpoint calibrates at the start of each step.
2. Join the Control Hub Wi-Fi from a trusted computer and open [Pedro AutoTune](http://192.168.43.1:10158/) in a browser. If the Hub address differs, use its address with port `10158`. The page uses WebSocket port `12649` for the session. Keep the network private.
3. Look for **Mecanum**, **Pinpoint**, **Foresight** and **Tests**. The browser starts a temporary `Pedro Tuning` Utility after each confirmation. Only confirm when the robot can perform the displayed motion. Stop the test immediately if the robot moves unexpectedly.

AutoTune displays results in the browser. It does not edit the project. Save the results before leaving the page. After each calibration, update the indicated source, run `.\build-local.bat` from the project root, install the new APK and reconnect before continuing.

## Tune in order

| Procedure | What to do | Where the result goes |
| --- | --- | --- |
| **Mecanum** | Support the chassis with all four wheels off the floor. Each confirmation spins one wheel at half power for up to three seconds. Identify the wheel and its direction from the diagram. If the two motors on a side disagree, check wiring and mounting. | Replace `REVERSE_LEFT` and `REVERSE_RIGHT` in [Constants.Drive](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Constants.java). The procedure uses the four configured drive names. |
| **Pinpoint** | Lower the robot onto the field with both four-bar pods in contact. Once the pose appears, push forward at least five inches, then press Stop. Repeat for a left push. Choose **MANUAL** and rotate the robot about the drive center 180° counterclockwise by hand. **AUTOMATIC** instead powers a half-power spin for up to five seconds. | In `Constants.Drive`, replace `REVERSE_X_POD`, `REVERSE_Y_POD`, `X_POD_LEFT_MM` and `Y_POD_FORWARD_MM`. The generated offsets are **already in millimeters**. The forward-travel X pod uses a left-positive offset. The sideways Y pod uses a forward-positive offset. |
| **Tests → Pose Test** | Move the robot by hand. A 24-inch forward push should add about 24 to X, a left push should increase Y and a left quarter turn should add about 1.57 radians. A turn about the drive center should leave X and Y nearly unchanged. | Correct the pod ports, directions or offsets before any powered floor test. |
| **Foresight** | Run on the actual playing surface with the robot at its operating weight. The procedure spins, accelerates, coasts and brakes repeatedly. Default maximum-speed runs request 48 inches, deceleration trials target 30 in/s and braking trials request 36 inches. Allow extra room for drift and braking in every direction. | Replace the **body** of the `c -> { ... }` lambda in [PedroConfig.foresightConfig()](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/PedroConfig.java) with the generated lambda body. Include all local controller declarations, gains, brake coefficients, speeds and decelerations. Keep the existing method wrapper. |

Pedro uses **inches and radians** for poses. Keep the Foresight output in its original units. The supplied coefficients are provisional. Record the battery condition, surface and payload with each result. Repeat tuning after changes to wheel traction, drive gearing or load.

## Check the result

**Pose Test** is the default and leaves the drivetrain unpowered. **Driving Test** and **Localization Test** use gamepad 1 directly. Center both sticks before confirming. **Odometry Test** automatically commands half power forward, then left, then turning for about one second each. **Hold Test** actively corrects displacement.

**Line**, **Curve** and **Interpolation** repeat until stopped. Start with a short distance and an empty field. Curves extend the selected distance both forward and left. Interpolation can command a half turn. Stop if tracking diverges. A completed test means the procedure finished, so check the actual endpoint and heading against measurements.

## Source

The [four registered procedures](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Tuning.java) use Pedro Pathing REV Hub 3.0.2 and AutoTune 1.0.3. The procedure sources are adapted from [Pedro Pathing Quickstart at d06a187](https://github.com/Pedro-Pathing/Quickstart/tree/d06a187702d5d44f6dfa307d0829c5936bec8ae7/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures), distributed under the same [FIRST license](../LICENSE). Local changes use the team's drive names and four-bar configuration, generate millimeter offsets, default to hand measurements, add movement prompts and stop handling, and use Android-compatible collections.
