# Two Tip Red and Blue Auto

**Two Tip Red Auto** follows the newest supplied Turtle Tracer export.
Red starts at field `(57, 7, -180 degrees)`. Only red adopts this update.
**Two Tip Blue Auto** preserves the previous route, its 180-degree field rotation,
and its separate first-pickup legs. Blue starts at `(87, 137, 0 degrees)`.

Red follows all five exported paths in order. Its `DriveToPickUp1` now chains both
first-pickup legs in one follower call, without a stop/relaunch at `(30.333, 8)`.
Blue still follows `DriveToPickUp1` and `line2` separately.
Each drive stage advances on `!follower.isBusy()`, as in the export.
Waits use strict `>` boundaries. At Red's two pickup endpoints only, a fresh pose
within **±1.5 inches in X AND ±1.5 inches in Y** counts as arrival, regardless of
remaining heading/velocity settling. The old path is stopped and the robot holds
that accepted position while the full pickup dwell runs. Shooting and parking
continue to use normal follower completion. No time-based skipping is enabled.
Blue's arrival behavior remains unchanged.
The final pickup and third shot are restored by the request to use the entire export.

| Stage | Exported path / endpoint | Wait | Intake | Transfer | Dropdown |
| --- | --- | ---: | --- | --- | --- |
| Preload shot | Start `(57, 7)` | 3 s | On at 2 s | On at 2.5 s | Up |
| Pickup approach | Red chained `DriveToPickUp1`: `(57, 7)` to `(30.333, 8)`, constant 180° | None | On | Off | Up |
| First pickup | Red second segment in the same chain: to `(9, 8)`, tangent heading | 1 s | On | Off | Up |
| Return to shot 2 | `ExitPickup1`: line + tangent cubic to `(38.333, 123.949)` | None during drive | Off | Off | Up |
| Shot 2 | Same endpoint, preserving path heading | 2 s | On immediately | On after 1 s | Lower |
| Second pickup | `PathToPickup3`: to `(48.144, 128.974)`, max 10 in/s | 2 s | On from path launch | Off | Down |
| Return to shot 3 | `PathToShoot3`: to `(38.333, 127.600)`, max 9 in/s | None during drive | Off | Off | Down |
| Shot 3 | Same endpoint, preserving path heading | 2 s | On immediately | On after 1 s | Raise |
| Park | `line7`: to `(10.667, 99)`, reverse tangent | None | Off | Off | Up |

The preload uses 2 seconds of spin-up, then 0.5 seconds of intake before transfer,
leaving 0.5 seconds of feeding within the export's 3-second wait. The other shots keep
their 1-second intake-before-transfer interval within each 2-second wait.
The five stationary waits total 10 seconds.

`ExitPickup1` starts with a constant-180° line from `(9, 8)` to `(17.056, 17.561)`.
Its cubic controls are `(58.123, 38.732)` and the newest correction
`(19.723, 116.986)` (6 inches left of the export), ending at `(38.333, 123.949)` with tangent heading.
The second-pickup quadratic control is `(47, 115)`, facing `(48.333, 141)`.
Red pickup 2 ends at `(48.144, 128.974)` (Y lowered 0.5 inch); shot 3 returns to `(38.333, 127.600)`,
and parking starts there. These endpoints differ from the previous blue route.
The return quadratic control is `(46.733, 115)`, facing `(48.333, 140.667)`.
Dwell stages retain the follower's existing endpoint hold, without injecting another heading.

Dropdown is raised immediately in INIT and again at START. It sweeps between 0.0 (up)
and 0.83 (down) over 0.8 seconds. Intake power is -0.66 and transfer power is +1.0.
The shooter starts at START and remains enabled through all paths and waits, using
the existing closest-net RPM/hood regression, -50 RPM adjustment, and 80-inch speed cap.
Turret tracking uses the existing alliance target selection. No extra shooting waits
are added. Fresh Pinpoint data is still required for targeting.

At 29 seconds, both turret commands become exactly 0.5, tracking and shooting stop,
and intake/transfer turn off. Path following may finish parking. Completion and STOP
also center the turret and stop all motors. Shooter encoder-fault protection remains.

Each auto preselects its matching Red/Blue Scrimage TeleOp. Both TeleOps raise the
dropdown in INIT/START and wait for a driver position reset plus fresh localization
before turret tracking starts. Red Options/Share resets remain `(9, 7)`/`(9, 137)`
at 180°; blue uses `(135, 137)`/`(135, 7)` at 0°.

Verification:

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkTwoTipRedAutoSequenceTest :TeamCode:checkScrimageLifecycleTest
```

Blue retains its previous red-canonical shot 2/shot 3 point `(38.333, 125.933)` and
second pickup `(48.144, 127.600)`, all rotated 180 degrees in the actual blue route.
Its speed limits, mechanism timing, and final pickup/shoot loop remain unchanged.

Local checks cover both chained red and separate-leg blue drive/wait transitions, strict wait boundaries, feed substeps,
dropdown lifecycle, route geometry and headings on both alliances, speed constraints,
reset gating, and the final-second turret override. They do not measure robot motion.
