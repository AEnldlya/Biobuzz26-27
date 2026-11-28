# Robot Configuration

## Saved servo-to-turret calibration

- User-provided ratio, saved November 19, 2026: **0.868965537**.
- Confirmed interpretation: one servo revolution produces **0.868965537 turret revolutions**.
- Applied in `ServoTurretAim` for **Biobuzz Motor Control** and **TeleOp Scrimage**.
- `turretServo` and `turretServo2` are Axon MAX/MINI MK2 positional servos, configured for full 360-degree travel with 500–2500 microsecond PWM. Program both servos for that full range.
- Both servo positions **0.5** point the shooter straight forward. User correction: clockwise turret rotation increases BOTH `turretServo` and `turretServo2`; they receive identical position commands and SDK directions remain FORWARD on both.
- Full turret travel is approximately **-156.414 to +156.414 degrees** from robot forward. Targets beyond travel are reported as limited; rotate the chassis to reach them.
- INIT centers the turret; after START it tracks the nearest red cell from the same Pinpoint pose as the distance display. Gamepad 1 Back pauses/resumes and holds the last commanded position when paused or localization is invalid.
- Starting field pose remains **(57, 9) inches, 180 degrees**. Current approximate red audience target (59.25, 57) requires about **90.895 degrees clockwise**, not a hard-coded 90-degree offset.
- Measured turret pivot is **(7, 6) inches** from the rear-left origin, **1.5 inches behind** the robot tracking center (7, 7.5). Both aim and nearest-cell distance use this pivot, rotated by robot heading. Starting pivot-to-goal distance is approximately **48.006 inches**. Servo telemetry is commanded position, not measured turret angle.
- Shooter-induced Pinpoint drift must be resolved for accurate aiming. There is no automatic position freeze based on shooter state.
- **Gamepad 1 Start/Menu** in Motor Control and Scrimage resets Pinpoint to **X=57 inches, Y=9 inches, heading=180 degrees**. Park at that physical pose and stop before pressing. One reset is requested per press, in INIT or while running. This sets position/heading without IMU recalibration; aiming and shot-distance updates wait for the next valid sensor sample. The screen counts reset requests and reports localization status.

This file records the Robot Controller hardware names expected by the active `states` OpModes after the archive, auto-speed, and turret updates.

## Active OpModes

Only the OpModes in `org.firstinspires.ftc.teamcode.states` should appear on the Driver Station:

- `Blue TeleOp States`
- `Red TeleOp States`
- `Blue CLOSE AUTO STATE`
- `BLUE FAR AUTO STATE`
- `RED CLOSE AUTO STATE`
- `RED FAR AUTO STATE`

All other OpModes were moved under `org.firstinspires.ftc.teamcode.archive` and disabled.

## Hardware Names

Configure these names in the Robot Controller configuration:

| Name | Type | Used by |
| --- | --- | --- |
| `frontLeftMotor` | DC motor | TeleOp drive |
| `frontRightMotor` | DC motor | TeleOp drive |
| `backLeftMotor` | DC motor | TeleOp drive |
| `backRightMotor` | DC motor | TeleOp drive |
| `intakeMotor` | DC motor | Intake / claw subsystem |
| `shooterMotor` | DC motor with encoder capability (`DcMotorEx`) | Shooter output and RPM feedback |
| `shooterMotor2` | DC motor with encoder capability (`DcMotorEx`) | Shooter output and RPM feedback |
| `turretMotor` | DC motor with encoder capability (`DcMotorEx`) | Turret rotation |
| `turretEncoder` | Analog input | Turret absolute angle feedback |
| `turretServo` | Axon MK2 positional servo | Clockwise-increasing turret actuator in Motor Control / Scrimage |
| `turretServo2` | Axon MK2 positional servo | Clockwise-increasing turret actuator in Motor Control / Scrimage |
| `rotateServo1` | Servo | Not used by TeleOp Scrimage |
| `rotateServo2` | Axon servo | Rotation control in Motor Control; not used by TeleOp Scrimage |
| `blockServo` | Servo | Blocker / claw subsystem |
| `aimServo` | Servo | Shooter aim |
| `dropdownServo` | Positional servo | Adjustable dropdown in Motor Control; A/B presets in TeleOp Scrimage |
| `pinpoint` | GoBilda Pinpoint | Odometry / heading |
| `limelight` | Limelight 3A | AprilTag targeting and far-zone ball lane selection |

## Motor Control dropdown servo

- Configure a positional servo named exactly `dropdownServo` on the Robot Controller.
- In **Biobuzz Motor Control**, hold **Gamepad 1 left stick right/left** to increase/decrease its position by **0.01** immediately, then every **200 ms** while held past the stick deadzone.
- Positions are bounded to **0.00-1.00**. Releasing the stick holds the last command.
- INIT reads the previous command without moving the dropdown. Telemetry displays the commanded position, not physical position feedback.
- Left stick up/down still controls `aimServo`; diagonal movement can adjust both servos.

## TeleOp Scrimage dropdown presets

- Scrimage no longer maps or commands `rotateServo1`, `rotateServo2`, or `blockServo`. The former B-button transfer-servo movement is removed.
- **Gamepad 1 left bumper** selects **A = 0.00**; **right bumper** selects **B = 0.83**.
- These are the user-selected endpoints. Tune with Motor Control, then edit `DROPDOWN_POSITION_A` and `DROPDOWN_POSITION_B` near the top of `TeleOpScrimage.java`; the bumper commands use these constants directly.
- The selected position is held after release. A simultaneous press of both bumpers is ignored. INIT preserves the previous command.
- Scrimage commands the selected endpoint directly (`DROPDOWN_FULL_TRAVEL_SECONDS = 0.0`); the servo's own speed is the only limit. An instant 0 -> 0.83 command once moved the dropdown only ~45 degrees while Motor Control's slow steps reach full travel, which points to servo power or a mechanical stall. If it stops short again, set `DROPDOWN_FULL_TRAVEL_SECONDS` to 0.3 (short ramp, still under 1 s) and check the servo's power supply. Telemetry "Dropdown target / current command" shows what is being sent; hardware travel remains unverified.
- `Dropdown target / current command` shows the requested endpoint and the progressing command. `STEPPED v1` identifies the updated control code.
- Telemetry displays the commanded position and both preset values.

## Legacy motor-driven turret notes (other OpModes)

- Other motor-driven turret OpModes use `turretMotor`; Motor Control and Scrimage use the two servos described above.
- Turret angle comes from the dedicated analog input named `turretEncoder`.
- The active turret code enforces a software hard limit from `-150` to `+150` degrees relative to the turret's starting position.
- `turretMotor` is set to `RUN_WITHOUT_ENCODER` with `BRAKE` zero-power behavior.
- If the turret tracks in the wrong direction, reverse the sign of the turret encoder integration in `SetTurretWithIMU` before tuning PID constants.
- If the turret motor moves the wrong direction, reverse `turretMotor` in the Robot Controller configuration before tuning PID constants.
- Current turret gear ratio passed by active states: `2.59375`.

## TeleOp Scrimage temporary shot regression

- Used only by `TeleOpScrimage`, via `TeleOpShotRegression`. Motor Control stays manual; autonomous shot tables are unchanged.
- Calibration: **35 inches = 3090 RPM, aimServo 0.07**; **48 inches = 3160 RPM, aimServo 0.16**.
- `RPM = 3090 + (distanceIn - 35) * 70 / 13 + RPM_INTERCEPT_OFFSET`. The current source setting for `RPM_INTERCEPT_OFFSET` is **0 RPM**; selected speeds are **3090 RPM at 35 inches** and **3160 RPM at 48 inches**, before driver trim. Original measurements and slope are retained.
- `aimServo = 0.07 + (distanceIn - 35) * 0.09 / 13`.
- Distance is horizontal turret-pivot-to-nearest-red-cell range, shared with turret aiming. The line extrapolates outside 35–48 inches; telemetry labels these estimates. Outputs are bounded to 0–6000 RPM and servo positions 0–1.
- Both shooter motors share the fitted RPM, corrected independently by their existing encoder-feedback controllers. Y still toggles the shooter, and A still feeds immediately. D-pad right/left adds/subtracts 60 RPM of trim on top of the fit.
- Shooter recovery power can reach **100%** when below target; it is no longer capped at target RPM / 6000. Each motor exits boost at target speed and coasts when more than 100 RPM above target. The calibrated RPM targets and encoder-fault shutdown remain in effect.
- INIT starts at the 48-inch wall preset until a valid Pinpoint distance arrives. On localization dropout, the last shot settings are held and labeled as held; the code does not present them as a live distance measurement.

## Legacy shooter notes (other OpModes)

- Both shooter motors are still powered together.
- Distance-based shooter targets use the old regression: `RPM = distance * 0.010472 + 3561.36`.
- Shooter RPM feedback averages `shooterMotor.getVelocity()` and `shooterMotor2.getVelocity()` when both encoders are usable.
- If only one shooter encoder is usable, feedback falls back to that encoder. If both are present, Driver Station telemetry shows each motor's RPM separately.
- If neither shooter encoder is live, shooter control uses direct motor power. The default no-encoder shooter power is `0.7`, and D-pad up/down in TeleOp adjusts it.

## Far-Zone Ball Targeting

- Far autos use Limelight pipeline `6` for AprilTag scoring and switch to pipeline `1` before each far-zone ball pickup.
- Pipeline `1` is expected to be an object detector for purple and green balls. If detector class names include `purple` or `green`, only those named detections are counted. If class names are different, detections are treated as balls only when they pass confidence and target-area thresholds.
- Ball detections are mapped to the closest existing pickup Y lane by comparing `DetectorResult.getTargetXDegrees()` against the expected horizontal angle from the current robot pose to each lane pose. Red lanes are approximately `4.75`, `24`, and `42`; blue lanes are approximately `-4.75`, `-24`, and `-42`.
- If no usable detections are available, or if lanes tie, the auto falls back to the existing cycle lane.
- Driver Station telemetry reports the active ball pipeline, selected lane, raw and usable detection counts, lane counts, and the latest detector sample.

## Autonomous Speed Notes

The four active autonomous state files use two Pedro path-end profiles:

- Score paths: velocity `5.0`, translational error `1.5`, heading error `Math.toRadians(3)`, timeout `0.75`
- Transit / pickup / park paths: velocity `7.0`, translational error `2.0`, heading error `Math.toRadians(4)`, timeout `0.6`
- Score path max power: `1.0`
- Pickup path max power: `0.85`
- Park path max power: `0.85`

Several fixed waits were shortened to reduce dead time while keeping settle/release gates in place, and pickup/scoring path launches now go through helper methods so power caps are applied consistently on every cycle.

The close-side autos now start the next pickup path immediately after the post-score claw reset. Park states are active again in the autonomous state machines and route through the park speed helper instead of launching the park path directly.
