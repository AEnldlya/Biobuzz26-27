# Three Tip First (Red)

`ThreeTipFirst.java` follows the Turtle Tracer export "ThreeTipRight" in field coordinates.
It starts at `(57, 7, -180 degrees)`, and every path holds a constant 180-degree heading.
It preselects **Red Scrimage TeleOp**.

| Stage | Export path / endpoint | Wait | Intake | Transfer | Dropdown |
| --- | --- | ---: | --- | --- | --- |
| Preload shot | Start `(57, 7)` | 3 s (added) | On at 2 s | On at 2.5 s | Up |
| Drive to pickup 1 | `DriveToShoot`: line to `(10, 7)` | None | On | Off | Up |
| Pickup 1 | `(10, 7)` | 1 s | On | Off | Up |
| Return to shot 2 | `BackToShoot`: line to `(57, 7)` | None | Off | Off | Up |
| Shot 2 | `(57, 7)` | 15 s (export: 5 s) | On | On after 1 s | Up |
| Drive to flower | `line3`: quadratic, control `(50, 49)`, to `(10, 48)` | None | On | Off | Lowers |
| Flower pickup | `(10, 48)` | 4 s | On | Off | Down |
| Return to final shot | `backTooShoot`: quadratic, control `(57, 49)`, to `(57, 20)` | None | Off | Off | Down |
| Final shot | `(57, 20)` | 3 s (added) | On | On after 1 s | Raises |

The export drives off at once and stops when it reaches the final shot. The preload shot
(Two Tip Red's 3-second timing) and the 3-second final shot are added. Shot 2's wait was
raised from the export's 5 s to 15 s on request. The other waits come from the export.
Stationary waits total 26 seconds. The robot reaches shot 2 at about 8 s and leaves at
about 23 s, so the flower pickup and final shot run into the 29-second cutoff.

The pickup paths still end at x = 10, but the arrival boxes are centered at x = 16:
`(16, 7)` and the flower `(16, 48)`. A pickup counts as reached when a fresh pose is
within **±1.5 inches in X and Y** of that point. The follower stops, holds that position, and the full
pickup wait runs. Shots use normal follower completion. No time-based skipping.

Shooter, turret, dropdown sweep and powers match Two Tip Red Auto. These are the shooter regression,
alliance target selection, intake -0.66, transfer +1.0, and a dropdown sweep from 0.0 to 0.83 in 0.8 s.
At 29 seconds the turret centers, the shooter stops and intake/transfer turn off.
The auto stops itself after the final shot.

Verification (does not measure robot motion):

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkThreeTipFirstTest
```
