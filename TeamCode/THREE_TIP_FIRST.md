# Three Tip First (Red)

`ThreeTipFirst.java` follows the Turtle Tracer export "ThreeTipRight" in field coordinates.
It starts at `(57, 7, -180 degrees)`, and every path holds a constant 180-degree heading.
It preselects **Red Scrimage TeleOp**.

| Stage | Export path / endpoint | Wait | Intake | Transfer | Dropdown |
| --- | --- | ---: | --- | --- | --- |
| INIT | Start `(57, 7)` | — | Off | Off | Sweeps up |
| Preload shot | Start `(57, 7)` | 3 s (added) | On at 2 s | On at 2.5 s | Up |
| Drive to pickup 1 | `DriveToShoot`: line to `(8, 7)` at the wall (export: `(10, 7)`), max 20 in/s from x = 25 | None (export: 1 s) | On | Off | Up |
| Return to shot 2 | `BackToShoot`: line from `(8, 7)` to `(57, 7)` | None | Off | Off | Up |
| Shot 2 | `(57, 7)` | Hold 8 s, then shoot 3 s | On after 8 s | On after 9 s | Up |
| Drive to flower | `line3`: quadratic, control `(50, 49)`, to `(10, 48)` | None | On | Off | Lowers |
| Flower pickup | `(10, 48)` | 4 s | On | Off | Down |
| Return to final shot | `backTooShoot`: quadratic, control `(57, 49)`, to `(57, 20)` | None | Off | Off | Down |
| Final shot | `(57, 20)` | 3 s (added) | On | On after 1 s | Raises |

The export drives off at once and stops when it reaches the final shot. The preload shot
(Two Tip Red's 3-second timing) and the 3-second final shot are added. On request, the
first pickup has no wait. It drives the export's line at full speed to x = 25, then at
most 20 in/s the rest of the way into the balls (`PICKUP1_SLOW_FROM_X`, `PICKUP1_SLOW_IN_PER_S`).
From full speed it brakes over about 9 in, so it is down to 20 in/s by about x = 16.
It was 10 in/s from x = 35, which was too slow: the final shot ran out of time.
The change saves roughly 1 s, by estimate (not timed on the robot).
Shot 2 holds 8 s with nothing feeding, then shoots. Its intake starts at 8 s and its
transfer at 9 s, and the robot leaves at 11 s. The flower wait comes from the export.
Estimated timeline: reach shot 2 at about 7 s, leave at about 18 s, reach the flower at about 21 s,
and leave it at about 25 s. The robot is back at the final shot around 28 s and the transfer starts
1 s later, so the final shot is still tight against the 29-second stop.

The first pickup drives all the way to the red wall: its path ends at `(8, 7)` and its arrival box is
centered there (`PICKUP1_X`). That is 49 in forward from the start (x = 9 still stopped short), so the Red Auto Pose Finder's
"NOW from start" x reads about 49 there. The flower path still ends at x = 10, with its arrival box
centered short of that at `(15, 48)`. A pickup counts as reached when a fresh pose is
within **±1.5 inches in X and Y** of that point. The first pickup therefore counts as reached from
x = 9.5 (47.5 in from the start). At the first pickup the robot then turns
straight back to shoot. At the flower it holds that position for the 4-second wait.
Shots use normal follower completion. No time-based skipping.

The dropdown is raised during INIT. It sweeps from its last command (for example, DOWN if the previous
run was cut off at the flower) up to 0.0 over 0.8 s, because an instant full-travel jump can
stall the Axon partway. It lowers the moment shot 2 ends, for the flower.

Shooter, turret, dropdown sweep and powers match Two Tip Red Auto. These are the shooter regression,
alliance target selection, intake -0.66, transfer +1.0, and a dropdown sweep of 0.8 s.
Confirmed on the robot on 2026-12-15: **0.0 is UP and 0.83 is DOWN**, the same as the TeleOp
bumpers (LB up, RB down). A test build with the two values swapped started DOWN at INIT and
went UP before the flower. The dropdown stays UP at INIT, for the preload, the first pickup
and shot 2. It goes DOWN when shot 2 ends.
At 29 seconds the turret centers, the shooter stops and intake/transfer turn off.
The auto stops itself after the final shot.

Verification (does not measure robot motion):

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkThreeTipFirstTest
```
