# Three Tip First (Red)

`ThreeTipFirst.java` follows the Turtle Tracer export "ThreeTipRight" in field coordinates.
It starts at `(57, 7, -180 degrees)`, and every path holds a constant 180-degree heading.
It preselects **Red Scrimage TeleOp**.

| Stage | Export path / endpoint | Wait | Intake | Transfer | Dropdown |
| --- | --- | ---: | --- | --- | --- |
| INIT | Start `(57, 7)` | — | Off | Off | Sweeps up |
| Preload shot | Start `(57, 7)` | 3 s (added) | On at 2 s | On at 2.5 s | Up |
| Drive to pickup 1 | `DriveToShoot`: line to `(10, 7)` | None (export: 1 s) | On | Off | Up |
| Return to shot 2 | `BackToShoot`: line to `(57, 7)` | None | Off | Off | Up |
| Shot 2 | `(57, 7)` | Hold 15 s, then shoot 3 s | On after 15 s | On after 16 s | Up |
| Drive to flower | `line3`: quadratic, control `(50, 49)`, to `(10, 48)` | None | On | Off | Lowers |
| Flower pickup | `(10, 48)` | 4 s | On | Off | Down |
| Return to final shot | `backTooShoot`: quadratic, control `(57, 49)`, to `(57, 20)` | None | Off | Off | Down |
| Final shot | `(57, 20)` | 3 s (added) | On | On after 1 s | Raises |

The export drives off at once and stops when it reaches the final shot. The preload shot
(Two Tip Red's 3-second timing) and the 3-second final shot are added. On request, the
first pickup has no wait. Shot 2 holds 15 s with nothing feeding, then shoots. Its intake
starts at 15 s and its transfer at 16 s, and the robot leaves at 18 s. The flower
wait comes from the export. The robot reaches shot 2 at about 7 s and leaves at about 25 s, so the flower
pickup and final shot run into the 29-second cutoff.

The pickup paths still end at x = 10, but the arrival boxes are centered at x = 16:
`(16, 7)` and the flower `(16, 48)`. A pickup counts as reached when a fresh pose is
within **±1.5 inches in X and Y** of that point. At the first pickup the robot then turns
straight back to shoot. At the flower it holds that position for the 4-second wait.
Shots use normal follower completion. No time-based skipping.

The dropdown is raised during INIT. It sweeps from its last command (for example, DOWN if the previous
run was cut off at the flower) up to 0.0 over 0.8 s, because an instant full-travel jump can
stall the Axon partway. It lowers the moment shot 2 ends, for the flower.

Shooter, turret, dropdown sweep and powers match Two Tip Red Auto. These are the shooter regression,
alliance target selection, intake -0.66, transfer +1.0, and a dropdown sweep from 0.0 to 0.83 in 0.8 s.
At 29 seconds the turret centers, the shooter stops and intake/transfer turn off.
The auto stops itself after the final shot.

Verification (does not measure robot motion):

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkThreeTipFirstTest
```
