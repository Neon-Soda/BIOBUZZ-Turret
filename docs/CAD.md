# Mechanical reference

These estimates come from the supplied Onshape export `Main Assembly.step` (AP242, millimetres). The assembly placements, shaft axes, belt wraps and repeated tooth features were compared in a common frame. The `#` numbers below identify entities in this specific STEP export. The 19.2:1 internal gearbox ratio and the installed servo models come from the robot description.

## Ratios for Constants.java

Each reduction is **input turns per output turn**. Multiply the desired roller RPM by the reduction to get motor RPM. A belt's tooth count describes its length. The pulley teeth determine the speed ratio.

| Output | Path from the motor or servo | Input turns per output turn |
| --- | --- | ---: |
| 104 mm mecanum wheel | 19.2:1 gearbox, 24T to 24T HTD | 19.2 |
| Both intake rollers | 20T to 60T, then 40T to 40T | 3 |
| Main 72 mm transfer wheel | 20T to 60T inferred, then 37T to 53T | 159/37 ≈ 4.2973 |
| 72 mm shooter wheel | Equal 48T gears link the motors, then a 20T to 30T belt | 1.5 |
| Turret ring | Each 80T servo gear drives the same 20T gear, then a coaxial 30T drives the 120T ring | 1 |

**Turret feedback** uses a separate ratio. The 120T ring drives a 47T encoder gear in the opposite direction. For an encoder configured for 8,192 quadrature counts per shaft turn, the magnitude is `8192 × 120 / 47 ≈ 20,915.745` counts per turret turn. A 30° motion should produce approximately 1,743 counts. The [REV encoder on Control Hub Encoder 0](Commissioning.md#hub-configuration) supplies raw counts independent of `frontLeft` motor reversal. Check that turning left increases the reported angle and adjust `ENCODER_SIGN` if necessary. Align the shooter forward before each TeleOp INIT, when software captures zero. The pose saved in the CAD file is about 10.1° to the right of centre.

## How to check the power paths

* **Drive.** The motor pulley `#1839152` is marked 24T. The wheel adapter `#2169742` has the same repeating HTD profile and radius. The 60T belt `#1634307` wraps these two pulleys at approximately 90 mm centre distance.
* **Intake.** The left motor `#608156` sits beside the intake motor bracket `#375363`. The 20T pulley `#552722` and 60T pulley `#288922` share the belt plane at STEP X ≈ +79.7 mm. The second belt `#135307` connects identical 40T pulleys `#611958` and `#612068` at X ≈ −44.7 mm.
* **Transfer.** The right motor `#552746` drives the 20T pulley `#499963` in the X ≈ −130.5 mm belt plane. Belt `#121501` wraps the intermediate shaft at a radius of 18.845 mm, matching the named 60T intake pulley. This intermediate 60T pulley is inferred from the belt geometry and needs a physical tooth count. The custom pulley `#297625` on that shaft has 37 repeated grooves spaced 9.73° apart. Belt `#134846` connects it to the labelled 53T pulley `#73986` on the 72 mm Gecko wheel shaft `#345156`. The 4.2973 ratio applies to this shaft. Other transfer rollers turn at different speeds.
* **Shooter.** The two 48T gears `#1115827` and `#1184240` mesh directly. Their shafts must turn in opposite physical directions. Belt `#641094` links the 20T upper motor pulley `#1190551` to the 30T pulley `#1429775` on the Rhino wheel shaft `#973654`. A separate 20T to 40T gear pair drives the auxiliary shaft at half the Rhino wheel speed in reverse.
* **Turret.** The 80T gears `#1136773` and `#1429708` share the pinion `#1112054`. Both SWYFT Torque servos run in continuous rotation mode with their shafts facing up. Verify neutral and matching rotation before coupling them. The pinion and 30T gear `#926508` share an axis 82.50 mm from the ring centre. The 47T gear `#668203` is on the REV encoder axis, 91.85 mm from the 120T ring `#720936`. These match the two nominal mesh distances for module 1.1.

## Chassis and camera geometry

The intake faces forward. STEP +Z is forward, +X is left and +Y is up. The chassis origin is on the nominal floor midway between the four drive wheels. Axle bores `#1430035` and `#1430072` lie at Y = 30.261 mm and Z = ±112.863 mm. The 52 mm wheel radius puts the floor at Y = −21.739 mm.

The 32 mm forward-travel pod `#2154753` sits 80.0 mm left of centre. The sideways-travel pod `#1853815` sits 112.863 mm behind centre. Their suspension positions differ in the export. Check contact and calibrate by turning the loaded robot in place.

### Turret-mounted Limelight 3A

| Reference frame and point | Forward (mm) | Left (mm) | Up (mm) |
| --- | ---: | ---: | ---: |
| Chassis origin to turret bearing centre | +4.173 | 0 | +260.670 |
| Bearing centre to lens aperture, rotating with the turret | +125.857 | 0 | +89.284 |
| Chassis origin to aperture with the turret facing forward | +130.030 | 0 | +349.954 |

The pivot reference lies halfway between the lower and upper bearing face centres `#668205` and `#668220`. Project the vector from that midpoint to aperture centre `#1209494` onto turret left `L = #612137`, forward `(−Lz, 0, Lx)` and up `(0, 1, 0)`. The outward normal `#670103` points **60° up with 0° yaw** relative to the shooter. The upright lettering on `#1205639` confirms **0° roll**.

`TargetTracker` uses the first two rows from `Constants.Vision` with the chassis heading and turret angle at image capture. The third row is a zero-angle check. Camera height gives the estimated target height. The shot table uses horizontal range from the pivot.

The aperture approximates the optical centre, which the STEP model does not specify. The outer glass centre `#1198536` sits 0.508 mm farther forward and 0.880 mm higher. Keep the CAD dimensions and mounting angles fixed for this assembly. Recalculate them from the model if the geometry changes.

**Check the live stream at your farthest shot.** With the [Limelight 3A's specified 42° vertical field of view](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a), the modelled 60° pitch puts the vertical centreline coverage at roughly 39° to 81° above horizontal. A distant target may sit below the frame.

## Physical checks before operation

* The export labels the ramp, ball gate and hood servos differently from the specified build. Use the actual goBILDA Torque, Axon Max and SWYFT Torque units for calibration. The hood model includes a 40T to 20T stage and a 25T pinion, but the complete servo-to-hood angle relationship could not be established. Measure servo endpoints and hood angles on the mechanism.
* Confirm the transfer intermediate pulley, motor and encoder directions, turret travel, cable clearance and servo limits before feeding balls. An RPM/hood table requires test shots.
