# Session 2026-12-18

- Camera height above water (mm): 1283 (50.5 in, tape from the front of the lens to the water surface)
- Camera position / angle: pointing straight down; turned 90° about its axis since 2026-12-17
  (that session's calibration was done with the camera sideways). Vertical and horizontal ruler
  placements in the middle agree within 0.3%, so the camera isn't tilted.
- Lighting (room lights, lamps, daylight?): middle lights off since the calibration was redone,
  including the background (re-taken 10:50) and every run. Before that: all lights on.
- Water level (mm): 457 (18 in)
- Calibration: made fresh this session
  - Lens: shared lens_calibration.json (2026-12-17); the camera turning doesn't affect it, focus fixed at 0
  - Scale: 0.9576 mm/px at 3 in deep (placements 02-04, spread 1.74%)
    - mm/px = 0.91684 + 0.01357 * depth_in (the per-inch rise comes from water's refraction, not measured)
    - calibration puts the camera at 1288 mm above the water; the tape says 1283 (+0.4%)
  - placement02 (bottom edge of the image) reads about 1.5% under the middle placements: the scale
    is slightly smaller near the frame edge. Kept it so the average covers the edge.
- Runs: run01 not useful (wrong psi/theta); run02 theta 15, period 0.75, fish ~3 in deep, swimming from frame 3879
- Anything unusual: placement01 (vertical) moved to calibration/ruler/rejected/. The magnifier's
  horizontal crosshair line wasn't showing, so its clicks were off (fixed in calibrate_scale.py).
- After run02: painted a green band (45 mm wide) around the tail end of the cylinder and a pink/orange
  band (50 mm wide) around the nose end; inner edges 207.5 mm apart. track.py uses them from run03 on.
