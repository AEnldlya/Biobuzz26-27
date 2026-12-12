# Two Tip Red and Blue Auto

Driver Station name: **Two Tip Red Auto**. Start at field `(57, 7, -180 degrees)`;
these are the supplied Turtle Tracer field coordinates, not start-relative coordinates.
**Two Tip Blue Auto** shares the same sequence and rotates all path/control points and
headings 180 degrees about field center: `(x, y) -> (144-x, 144-y)`, heading +180 degrees.
Blue starts at `(87, 137, 0 degrees)` and targets the blue nets.
The older `RED AUTO` remains separate; it also centers at completion/STOP or at 29 seconds.

Dropdown is commanded **UP (0.0) immediately in INIT and again at START**.
The shooter starts at START and remains enabled through every drive, pickup, wait,
and the final park path until **29.0 seconds**. At 29 seconds, regardless of stage or
localization, both turret servos are commanded to **exactly 0.5** (no trim or slew),
tracking is latched off, and feeding/shooting stop. Path following may finish parking.
Normal completion and STOP also command 0.5 and shut down all motors. Existing
shooter encoder-fault protection remains active.

| Stage | Path / location | Wait after arrival | Intake | Transfer | Dropdown |
| --- | --- | ---: | --- | --- | --- |
| Shot 1 | Start `(57, 7)` | 4.5 s total | Off 0–2 s, on 2–4.5 s | Off 0–3 s, on 3–4.5 s | Up |
| Pickup 1 | `DriveToPickUp1` to `(9, 8)` | 1.0 s | On from path launch through dwell | Off | Up |
| Return to shot 2 | Original chained `ExitPickup1` line + curve | None while driving | Off | Off | Up |
| Shot 2 | `(43.506, 124.572)` | 2.8 s total | On immediately on arrival | On after 1.0 s | Lower on arrival |
| Park immediately after shot 2 | Straight line from `(43.506, 124.572)` to `(12.543, 96.896)` | None | Off | Off | Raise on departure |

The final pickup and third shot have been removed from both alliances. After shot 2's
2.8-second wait, the robot goes directly to parking, with intake/transfer off and the
dropdown raising. The retained first pickup and chained exit curve are unchanged.
Shot 2 uses heading -215.7853509979435 degrees; the park line interpolates from that
heading to 180 degrees, so it starts with the actual shot-2 orientation.
No extra turn paths or spin-up waits are inserted. A shooting
wait begins as soon as a fresh localized pose reaches within **1.5 inches** of the
endpoint, rather than waiting for Pedro's heading/velocity settle. If a path ends
short, its timeout alone does not count as arrival.

Dropdown moves between 0.0 (up) and 0.83 (down), using the existing 0.8-second sweep
rate after INIT. Intake power is -0.66 and transfer power is +1.0, matching `RED AUTO`.
The waits above include the feed subsequences; they are not extended by them.

Turret uses the existing `ServoTurret` with closest-alliance-cell target hysteresis.
`ScrimageShooter` supplies the existing closest-net RPM/hood regression, -50 RPM
adjustment, and 80-inch speed cap. Fresh Pinpoint samples provide field pose; invalid
samples hold the last turret/shot settings as in TeleOp. The timed transfer sequence
does not add an extra readiness wait.

## TeleOp handoff

Each auto preselects its matching **Red Scrimage TeleOp** or **Blue Scrimage TeleOp**.
Both TeleOps raise the dropdown during INIT and at START. Neither assigns a starting
field pose nor commands a turret position at initialization. START alone does not arm
tracking. A driver position reset followed by a fresh Pinpoint read enables tracking;
a reset performed during INIT also enables tracking after START.

- Red: Gamepad 1 Options resets `(9, 7, 180 degrees)`; Share resets `(9, 137, 180 degrees)`.
- Blue: Options resets `(135, 137, 0 degrees)`; Share resets `(135, 7, 0 degrees)`.
- Gamepad 2 corner-reset buttons also enable tracking. Their field corners rotate for blue.
- Place the robot at the selected reset corner and stop before pressing a reset.
- Blue shooter RPM uses distance to the closest blue net with the same regression/80-inch cap.

The three stationary waits total 8.3 seconds. Drive time must fit the remainder of
the autonomous period; hardware timing and path tracking still need a robot run.

Verification:

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkTwoTipRedAutoSequenceTest :TeamCode:checkTeleOpShotRegressionTest
.\gradlew.bat :TeamCode:checkScrimageLifecycleTest
```

The virtual-clock sequence test covers each path transition and arrival wait,
intake/transfer boundaries, the direct shot-2-to-park transition, dropdown state, shooter
enable throughout the run, completion, and delayed loop updates.
