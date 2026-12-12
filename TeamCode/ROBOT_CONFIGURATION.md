# Robot Configuration

## Saved servo-to-turret calibration

- User-provided ratio, saved November 19, 2026: **0.868965537**.
- Confirmed interpretation: one servo revolution produces **0.868965537 turret revolutions**.
- Applied in `ServoTurretAim` for **Biobuzz Motor Control** and **TeleOp Scrimage**.
- `turretServo` and `turretServo2` are Axon MAX/MINI MK2 positional servos, configured for full 360-degree travel with 500–2500 microsecond PWM. Program both servos for that full range.
- Both servo positions **0.5** point the shooter straight forward. User correction: clockwise turret rotation increases BOTH `turretServo` and `turretServo2`; they receive identical position commands and SDK directions remain FORWARD on both.
- Every valid tracking update sends both position commands and explicitly enables PWM on both ports, including while holding a target. The two hardware names must refer to different physical ports; INIT rejects a duplicate port mapping. Telemetry shows both connections and the last positions sent. Scrimage's reset lockout still prevents output writes until position is reset.
- Calibrated turret travel is **-156.414 to +156.414 degrees**, using the original **0.0–1.0** servo range. **0.5 remains forward/zero**, and the gear ratio is unchanged.
- All servo-turret OpModes again select the current reachable aim directly, using the original **400 deg/s** command slew. The forced/latched reverse-sweep planner has been removed. Changes to the aim take effect on the next valid update; tracking never inserts a center waypoint.
- Motor-turret OpModes also use direct reachable-target selection, with linear mechanical error and normal feedforward; no committed reverse-sweep state remains.
- Local command-path checks verify target responsiveness, reset behavior, and paired output commands; they do not measure physical turret angle.
- Position resets clear aim readiness without zeroing the turret's mechanical command, and remove PWM while waiting for a fresh pose. Gamepad 2 Share pause and Scrimage/Motor Control STOP disable both turret outputs. The original tracking range/rate is restored; no servo hardware or firmware fault has been established.
- **Red Scrimage TeleOp** and **Blue Scrimage TeleOp** assign no initial pose and do not command the turret during INIT. A driver position reset plus a fresh Pinpoint read is required before turret tracking can move. Both raise the dropdown in INIT and START. Other modes may still center on INIT. Gamepad 2 Share/Back pauses/resumes tracking.
- **Two Tip Red Auto / Two Tip Blue Auto** force BOTH turret commands to exactly **0.5** at completion/STOP or **29 seconds**, whichever comes first; the 29-second override also disables feeding/shooting. Each auto preselects its alliance's Scrimage TeleOp. Blue rotates red paths/reset poses by 180 degrees and uses the closest blue net. See [TWO_TIP_RED_AUTO.md](TWO_TIP_RED_AUTO.md).
- Starting field pose remains **(57, 7) inches, 180 degrees**. Current approximate red audience target (59.25, 57) requires about **90.859 degrees clockwise**, not a hard-coded 90-degree offset.
- Measured turret pivot is **(7, 6) inches** from the rear-left origin, **1.5 inches behind** the robot tracking center (7, 7.5). Both aim and nearest-cell distance use this pivot, rotated by robot heading. Starting pivot-to-goal distance is approximately **50.006 inches**. Servo telemetry is commanded position, not measured turret angle.
- Shooter-induced Pinpoint drift must be resolved for accurate aiming. There is no automatic position freeze based on shooter state.
- **Gamepad 1 Options/Start** in Motor Control and Scrimage resets Pinpoint to **X=9.1 inches, Y=7.1 inches**; **Gamepad 1 Share/Back** resets to **X=9.1 inches, Y=135.9 inches**. Both reset heading to **180 degrees**, matching the starting direction. Park at the corresponding physical location and stop before pressing. Options takes priority if both buttons are pressed together. One reset is requested per press, in INIT or while running. This sets X/Y and heading without IMU recalibration; aiming and shot-distance updates wait for the next valid sensor sample. The screen counts reset requests and reports localization status.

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
- **Gamepad 1 left bumper** sends `dropdownServo` (Axon) to **0.0** (`DROPDOWN_UP`); **right bumper** to **0.83** (`DROPDOWN_DOWN`). The command sweeps the full travel in `DROPDOWN_TRAVEL_SECONDS` (0.8 s) because an instant full-travel jump stopped at 45-90 degrees, likely the Axon current burst browning out servo power. If it still stops short, check servo power (Servo Power Module or another hub port).
- It holds the last position after release. Nothing moves the dropdown during INIT.

## Gamepad 2 corner resets (TeleOp Scrimage and Motor Control)

Push the robot **square into a field corner** (both sides flat on the walls), then press:

| Button | Corner (as seen from the red drive team: blue wall ahead, audience on the right) | Field corner |
|---|---|---|
| A | near-right: red wall + audience wall | (0, 0) |
| X | near-left: red wall + far wall | (0, 144) |
| Y | far-left: blue wall + far wall | (144, 144) |
| B | far-right: blue wall + audience wall | (144, 0) |

The heading snaps to the nearest 90 degrees and the robot center is placed 7 / 7.5 in from the walls (14 x 15 in robot) for that heading. Use it whenever turret aim drifts, especially before shooting from the far half. Telemetry shows the last reset.
## Legacy motor-driven turret notes (other OpModes)

- Other motor-driven turret OpModes use `turretMotor`; Motor Control and Scrimage use the two servos described above.
- Turret angle comes from the dedicated analog input named `turretEncoder`.
- The active turret code enforces a software hard limit from `-150` to `+150` degrees relative to the turret's starting position.
- `turretMotor` is set to `RUN_WITHOUT_ENCODER` with `BRAKE` zero-power behavior.
- If the turret tracks in the wrong direction, reverse the sign of the turret encoder integration in `SetTurretWithIMU` before tuning PID constants.
- If the turret motor moves the wrong direction, reverse `turretMotor` in the Robot Controller configuration before tuning PID constants.
- Current turret gear ratio passed by active states: `2.59375`.

## Photo-paired shot regression

- Used by `TeleOpScrimage` and autonomous `ScrimageShooter`, via `TeleOpShotRegression`. Motor Control remains manual.
- Five speed/location photo pairs, equations and validation are recorded in [SHOT_REGRESSION.md](SHOT_REGRESSION.md).
- For actual `d = distanceIn`: `RPM = 3019.497147290056 + 0.4592580508257842 * (min(d, 80) - 34.67)^2 - 50`. Final speed including trim is capped at this adjusted 80-inch value (and 0–6000 RPM hardware limits).
- `aimServo = clamp(1.239722790872492 - 0.008021995851557185 * d, 0.0, 1.0)`; these are direct servo commands.
- Calibration R²: RPM **0.940203**, hood **0.957138**. Leave-one-out R²: RPM **0.768443**, hood **0.888599**; additional robot shots are needed for independent validation.
- Distance is the shorter actual range from the shared turret pivot (1 inch behind robot center) to the two red nets. Both TeleOp and autonomous use this closest-net distance, independently of turret target selection. While driving, Scrimage TeleOp adds the turret's moving-shot lead to it (see below); the lead is exactly 0 standing still, so standing shots are unchanged. Outside the measured range, extrapolate both equations and label it in telemetry. The quadratic rises on either side of its 34.67-inch vertex.
- Both shooter motors share the fitted RPM, corrected independently by their existing encoder-feedback controllers. Y still toggles the shooter, and A still feeds immediately. D-pad right/left adds/subtracts 60 RPM of trim on top of the fit.
- Shooter recovery power can reach **100%** when below target; it is no longer capped at target RPM / 6000. Each motor exits boost at target speed and coasts when more than 100 RPM above target. The calibrated RPM targets and encoder-fault shutdown remain in effect.
- INIT starts at the wall preset (3090 RPM after the -50 RPM adjustment, hood 0.82) until a valid Pinpoint distance arrives. On localization dropout, the last shot settings are held and labeled as held. Applying the same calibration to the FAR net remains an unvalidated symmetry assumption. Hood continues to use actual distance beyond 80 inches; R² values above describe the original fit before the -50 RPM tuning offset.

## Shooting while moving + auto-fire (Red/Blue Scrimage TeleOp)

- **Moving aim:** the servo turret leads the goal by robot field velocity x `ServoTurret.FLIGHT_TIME_S` (ball keeps the robot's velocity), aiming from where the robot will be `AIM_LATENCY_S` (0.08 s, unmeasured servo-lag estimate) ahead. Shot RPM/hood use the lead point's distance. Pinpoint velocity is smoothed (`VELOCITY_FILTER_S` 0.05 s); below 1.5 in/s and 4 deg/s the robot counts as still (no lead). Biobuzz Motor Control's servo turret leads the same way. Autos still aim standing (`update(robot, goal, ...)`).
- **Auto-fire (ON at start):** with the shooter on, the transfer runs by itself whenever position is valid, the turret is settled on the (lead) aim, the flywheels are at speed, the shot is within 80 in, and the robot is under 40 in/s and 120 deg/s (`AutoFire`). It stops the moment any of those fails, so the next ball waits (e.g. for flywheel recovery). There is no ball sensor. Telemetry `AUTO-FIRE` names what it is waiting for.
- **Controls:** Gamepad 1 **B** toggles auto-fire (turning it on also starts the shooter). **A** still feeds manually regardless; **left trigger** blocks all feeding. Gamepad 2 **D-pad up/down** changes the flight time by 0.05 s (kept until the Robot Controller app restarts, shown as `Moving shot ... flight`).
- **Tuning flight time (~1.0 s measured at 48 in on 2026-11-17, before the current shot fit):** drive steadily sideways past the goal while it fires. Misses AHEAD in the driving direction -> increase; misses BEHIND -> decrease. Then copy the value into `ServoTurret.FLIGHT_TIME_S`. If shots trail only while spinning, raise `AIM_LATENCY_S`.
- If auto-fire sits on "flywheels getting to speed" while the RPM looks fine, the shooter readiness tolerances (100 RPM, motors within 100 RPM of each other) are too tight for this robot.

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
