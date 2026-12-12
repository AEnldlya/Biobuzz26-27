# Photo-paired shot regression — 2026-12-06

## Pairing and transcription

The ten supplied files are photos, not videos. They contain no EXIF capture timestamps.
Pairing therefore follows the user's capture/import ordering: first speed with first
location, second speed with second location, and so on within those two sequences.
No samples were dropped or reordered by distance to improve fit quality.

| Pair | Speed photo | Location photo | Turret-pivot distance (in) | Selected/target RPM | Aim servo command | Robot X, Y (in) | Heading (deg) |
| --- | --- | --- | ---: | ---: | ---: | --- | ---: |
| 1 | 1 | 2 | 50.07 | 3140 | 0.82 | 57.23, 6.94 | 180.5 |
| 2 | 4 | 3 | 51.00 | 3140 | 0.84 | 45.37, 7.69 | 177.6 |
| 3 | 5 | 6 | 47.16 | 3090 | 0.87 | 40.39, 13.45 | 174.7 |
| 4 | 8 | 7 | 34.67 | 3030 | 0.96 | 43.29, 25.77 | 177.1 |
| 5 | 9 | 10 | 45.05 | 3050 | 0.88 | 83.43, 19.35 | 195.9 |

Use the photographed selected/target RPM, not a single transient measured encoder value:
the regression must reproduce the commanded settings. All five location photos select
the red AUDIENCE cell. Servo values are direct commands; do not subtract them from one.

## Model and validation

Let `d = min(actual turret-pivot distance to the red AUDIENCE net, actual turret-pivot
distance to the red FAR net)` in inches, including outside the measured range.

```text
RPM = 3019.497147290056 + 0.4592580508257842 * (min(d, 80) - 34.67)^2 - 50
hood = clamp(1.239722790872492 - 0.008021995851557185 * d, 0.0, 1.0)
```

The quadratic RPM basis has its vertex fixed at the shortest measurement, giving two
fitted coefficients and nondecreasing RPM above 34.67 inches. Below that vertex, the
same quadratic increases RPM as distance decreases. Hood uses a
two-coefficient straight line. The old six-shot approach/servo inverse and its accumulated
RPM offset are replaced completely. No extra angle interaction is inferred from five shots.

| Model | Calibration R² | Leave-one-out R² (fixed basis) |
| --- | ---: | ---: |
| RPM versus distance, straight line (comparison) | 0.785007 | -1.285752 |
| RPM, selected monotone quadratic | 0.940203 | 0.768443 |
| Hood, selected straight line before hardware clipping | 0.957138 | 0.888599 |

Both selected calibration fits exceed the requested R² > 0.8. Hardware-clipped hood
predictions also exceed 0.8. These are calibration fit scores, not shot success rates.
The leave-one-out diagnostics keep the chosen basis and 34.67-inch anchor fixed while
refitting coefficients. Model choice used these five samples; this is not independent
validation. Collect additional shots, especially between 35 and 45 inches, before treating
the fit as validated on the field. The unconstrained quadratic scored 0.974777 in-sample
but dipped near 38 inches and was unstable under leave-one-out, so it was not selected.

## Runtime behavior

- `TeleOpShotRegression` supplies both `TeleOpScrimage` and `ScrimageShooter` autonomous settings.
- Geometry uses `ServoTurretAim.pivotX/pivotY`, currently 1 inch behind robot center,
  matching the pivot used by the photographed distance display.
- Both TeleOp and autonomous feed the shorter actual net range directly into the regression.
  Turret target hysteresis, the selected autonomous cell, and moving-shot aim lead do not
  change this input. Turret aiming retains its own target selection.
- RPM and hood follow distance; driver RPM trim still adds directly without changing hood.
- Before valid localization, the wall preset is 3090 RPM / hood 0.82 (photographed RPM minus 50).
- Invalid localization holds the last settings and labels them held.
- Outside 34.67–51.00 inches, both equations extrapolate using actual distance;
  telemetry labels the extrapolation. As requested on 2026-12-08, RPM uses at most 80 inches
  and is lowered by 50 RPM. Final RPM including driver trim cannot exceed that adjusted
  80-inch speed; the 0–6000 RPM and servo command 0–1 hardware limits also apply.
  Hood continues to use actual distance beyond 80 inches.
- The same distance equations apply to either closest net. Symmetric shot behavior remains
  an assumption: these photos calibrate only the AUDIENCE cell.

## Reproduce checks

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:checkTeleOpShotRegressionTest
```

The Java test includes all five transcribed pairs, independently refits the coefficients,
calculates calibration and leave-one-out R², and checks pivot geometry, monotonicity above
the quadratic vertex, extrapolation on both sides, hardware limits, RPM trim, dropout and recovery.

The R² scores above describe the original fitted calibration before the requested -50 RPM
tuning offset. They do not describe the offset commands against the original measured RPM.
