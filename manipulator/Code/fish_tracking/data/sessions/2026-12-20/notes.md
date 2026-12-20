# Session 2026-12-20

- Camera height above water (mm):
- Camera position / angle:
- Lighting (room lights, lamps, daylight?):
- Water level (mm):
- Calibration: copied from 2026-12-19 (camera not moved)
- Anything unusual: pull wires moved slightly since 2026-12-19 (new background taken with them in place).
  Up to run02 the Pi may have been running an old build that drove roll on channel 2 while the
  servo is on channel 0, so roll was probably uncontrolled in run01 and run02.

## Turning tests

roll_center 10 from run03 on. Left/right on this assembly is a mix of psi and theta (about 10 : 16),
so both get a center (bias) in that ratio. Battery is written as 11.7 V in every run; it wasn't
recorded again between runs. Full launch commands are in each meta.json.

| Run | Period s | fast_fraction | psi center+-amp | theta center+-amp | Result |
|---|---|---|---|---|---|
| run01 | 0.75 | 0.5 | 0 | 5+-15 | not tracked |
| run02 | 0.5 | 0.5 | 2.5+-10 | 4+-16 | 0.9 s long, not useful |
| run03 | 0.5 | 0.5 | 2.5+-10 | 4+-16 | fast (149 mm/s), hardly turned: 1.5 deg/s |
| run04 | 0.5 | 0.5 | 5+-10 | 8+-16 | mild turn: 1.3 deg/s, radius 6.2 m; wires slack |
| run05 | 0.4 | 0.5 | 6.25+-8.75 | 10+-14 | too little push to move forward; not tracked |
| run06 | 0.7 | 0.35 | 5+-10 | 8+-16 | 4.4 deg/s, 1.2 m; sank, stopped and pulled by the wire at the end |
| run07 | 0.7 | 0.35 | 5+-10 | 8+-16 | 3.2 deg/s, 1.8 m |
| run08 | 0.7 | 0.5 | 5+-10 | 8+-16 | cut off: under 2 s at full speed, not useful |
| run09 | 0.7 | 0.5 | 5+-10 | 8+-16 | 2.7 deg/s, 2.3 m |
| run10 | 0.8 | 0.3 | 5+-10 | 8+-16 | 5.5 deg/s, 1.1 m; ignore summary.json's beat frequency and speeds (bands lost at 2-3 s) |
| run11 | 0.8 | 0.3 | 5+-10 | 8+-16 | best: 6.4 deg/s, 0.8 m, 60 deg in 9.1 s; started with m |

Rates are from the steady, near-top-speed part of each run (plot_turns.py; run03 was fitted separately
the same way). All turns are clockwise on screen. Period and fast_fraction changed together in the
best gait, so it isn't known which one matters more: an even beat at 0.8 s was never run.
