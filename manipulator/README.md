# Robotic Fish Tail: a 3-RRS Parallel Manipulator

This is the tail of a small unmanned underwater vehicle (a robotic fish). The tail is a **3-RRS
parallel manipulator**: three servo-driven legs tilt and raise a platform, and a fourth servo rolls
the fin. By beating the tail in a sine wave, the fish swims. By shifting the beat to one side and
making it uneven, it turns.

![The fish turning in the tank: camera view on the left, tracker overlay on the right](docs/images/turn_run11.gif)

*The best turn so far (run 11, 2026-12-20), in real time: 60° in 9.1 s. Left: the overhead camera,
brightened. Right: the same video with what the tracker measures drawn on top: the two painted
bands, the heading (cyan) and the tail (orange).*

**Why this tail?** Most robotic fish flap a stiff fin in a flat, 2-D motion. Real fish move their tail
fins in 3-D. This tail can pitch, heave and roll the fin, so it can be used to test how 3-D and
asymmetric strokes change thrust and turning on a whole swimming vehicle.

The repo holds:

- the mechanical design (SolidWorks parts and printable STLs)
- the inverse kinematics (MATLAB first, then Python)
- the ROS 2 software that runs the robot on a Raspberry Pi
- an overhead-camera tracker that measures how the fish swims

**Contents:** [The robot](#the-robot) · [How it works](#how-it-works) ·
[Repository layout](#repository-layout) · [Hardware](#hardware) ·
[Running the robot](#running-the-robot) · [Kinematics](#kinematics) ·
[Fish tracking and results](#fish-tracking) · [Known limitations](#known-limitations) ·
[Credits](#credits)

## The robot

| In the water | Out of the water |
|---|---|
| ![The fish hanging in the tank, seen from the side](docs/images/fish_underwater_side.jpg) | ![The assembled fish on its stand above the tank](docs/images/fish_out_of_water.jpg) |

A silicone sock seals the moving tail. The painted green and pink bands are for the camera tracker.

| CAD model | The manipulator without the sock and fin |
|---|---|
| ![CAD model of the fish with a see-through hull](docs/images/cad_assembly.png) | <img src="docs/images/manipulator.jpg" width="380" alt="The three servo-driven legs holding up the platform, with the roll servo on top"> |

The tail moving on the bench, before it was sealed:

<img src="docs/images/tail_in_air.gif" width="360" alt="The tail sweeping from side to side in air">

## How it works

```
 trajectory           inverse kinematics        servo driver
 (sine wave,   ──►  pose → 3 leg angles  ──►  PCA9685 → 4 servos
  joystick, CSV)      (+ roll pass-through)
                                ▲
 homing (limit switches) ───────┘   leak sensor ──► cuts servo power if wet
```

1. **Homing.** On startup each leg moves slowly until it presses its limit switch. That sets the
   zero position of every leg.
2. **Trajectory.** A node publishes the platform pose the tail should have: height (mm), two tilt
   angles, psi and theta (deg), and roll (deg). Usually this is a sine wave.
3. **Inverse kinematics.** The IK node works out the three leg angles that give that pose.
4. **Servos.** The servo node sends those angles to the servos through a PCA9685 PWM board.
5. **Safety.** A moisture sensor checks for leaks. If it gets wet, the servos go limp and stay off.

Once the vehicle dives, WiFi is lost, so the system is started inside `tmux` on the Pi and runs on
its own.

## Repository layout

| Folder | What's inside |
|---|---|
| [`CAD/Parts`](CAD/Parts) | SolidWorks parts and assemblies |
| [`CAD/Exports`](CAD/Exports) | STL files for 3D printing |
| [`Code/Python/ros2_ws`](Code/Python/ros2_ws) | ROS 2 (Jazzy) packages that run the robot |
| [`Code/Python/tests`](Code/Python/tests) | Standalone scripts for checking the hardware by hand (servos, switches, sensors) |
| [`Code/fish_tracking`](Code/fish_tracking) | Camera tracking of the fish in the tank: tail beat, speed and heading |
| [`Code/Matlab`](Code/Matlab) | Early IK solvers and trajectory export |
| [`Code/Arduino`](Code/Arduino) | Early servo test sketches, from before the move to the Pi |
| [`docs/images`](docs/images) | Pictures and GIFs used in this README |

### ROS 2 packages

| Package | Role |
|---|---|
| `manipulator_bringup` | Launch files that start the whole system |
| `manipulator_homing` | Homes the three legs against their limit switches |
| `manipulator_ik` | Inverse kinematics: pose → leg angles; also makes offline trajectory tables |
| `manipulator_servos` | Drives the servos; stops them on a leak |
| `manipulator_leak` | Reads the moisture sensor |
| `manipulator_trajectory` | Pose sources: sine wave, mouse "joystick", CSV playback |
| `manipulator_interfaces` | Custom messages (`Pose`, `JointAngles`, `HomingStatus`) |

## Hardware

<img src="docs/images/cad_labeled.png" width="320" alt="Labeled CAD model: tail, roll servo S4, moving platform, platform servos S1 to S3, fixed platform">

- Raspberry Pi running ROS 2 Jazzy
- PCA9685 servo driver over I2C (50 Hz)
- 3 leg servos (PCA channels 1, 4, 7) and 1 roll servo (channel 0)
- 3 limit switches for homing (GPIO 17, 27, 22)
- LM393 moisture sensor for leak detection (power on BCM 23, signal on BCM 24)
- Custom legs and platforms with ball joints and bearings, first 3D-printed and later remade in aluminum

The electronics slide into the hull as one unit, with the battery at the nose end:

<img src="docs/images/electronics.jpg" width="600" alt="Electronics tray out of the hull, with the Raspberry Pi, wiring and battery">

## Running the robot

Build the workspace:

```bash
cd Code/Python/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Python dependencies: `numpy`, `scipy`, `sympy`, `pygame`, `gpiozero`, `adafruit-circuitpython-pca9685`
(with Adafruit Blinka for `board`/`busio`).

**Swim with a sine wave** (homing, leak check, IK and the sine wave all start together):

```bash
ros2 launch manipulator_bringup full_system_live.launch.py psi_amplitude:=10.0 period:=2.0
```

Write parameter values as floats (`10.0`, not `10`). A misspelled argument is ignored without an
error, so check the sine node's start-up line in the log.

**Turn.** The `fast_fraction` parameter makes the beat uneven (0.5 is an even sine; it can be
0.2–0.8). The best turn so far:

```bash
ros2 launch manipulator_bringup full_system_live.launch.py \
  roll_center:=10.0 psi_center:=5.0 psi_amplitude:=10.0 \
  theta_center:=8.0 theta_amplitude:=16.0 period:=0.8 fast_fraction:=0.3
```

**Play back a precomputed table** (skips the live IK):

```bash
ros2 launch manipulator_bringup full_system.launch.py csv_path:=/absolute/path/to/table.csv
```

Example tables are in `manipulator_ik/data/`.

**Drive it with the mouse:** launch `system_launch_gui.py` by its file path, then
`ros2 run manipulator_trajectory joystick_node`. Start the joystick before homing finishes.

## Kinematics

<img src="docs/images/pose_definition.png" width="320" alt="Manipulator pose: height, tilt from theta and phi, and roll about the tilted axis">

*Height, tilt and roll. The angle labeled φ here is called `psi` in the code.*

The platform pose is set by its height and two tilt angles, using the rotation
`R = Ry(psi) · Rx(theta)`. The legs sit 120° apart. For each leg the IK solves for the servo angle
(alpha) and the passive elbow angle (beta) that place the leg's ball joint on the platform. The
Python node builds the equations with `sympy` once, then solves each pose with `scipy.optimize.fsolve`
(about 5–13 ms per pose).

Geometry (mm): platform radius 56.17, base radius 14.78, base height 40.5, links L1 = 36 and L2 = 42.4.

If you change the geometry, change it in all three of `ik_node.py`, `generate_trajectory_table.py`
and `test_lambdify_speed.py`, then regenerate the CSV tables.

Background reading: X.-J. Liu and J. Wang, *Parallel Kinematics: Type, Kinematics, and Optimal Design*,
Springer, 2014 ([doi:10.1007/978-3-642-36929-2](https://doi.org/10.1007/978-3-642-36929-2)).

## Fish tracking

A Logitech C920 camera looks down on the tank. The fish's hull has a green band at the tail end and
a fluorescent pink band (it looks red on camera) at the nose. The tracker looks for both bands and the
fin in every frame. From these it measures tail-beat frequency and amplitude, speed, and heading.

```bash
cd Code/fish_tracking
python -m venv venv && source venv/bin/activate
pip install -r requirements.txt

python session.py new                      # a new session folder for the day
python capture_background.py               # photo of the empty tank
python record.py --theta-amplitude-deg 15 --period-s 0.75
python track.py run01                      # -> track.csv, summary.json, overlay.mp4
```

Lens and scale calibration (`calibrate_lens.py`, `calibrate_scale.py`) only need redoing if the
camera moves. Run one tracking job at a time: it is CPU-heavy.

### Results so far: swimming straight (2026-12-18)

<img src="docs/images/swim_straight.gif" width="480" alt="The fish swimming forward across the tank, with the tracker overlay">

An even beat (theta ± 15°, 0.75 s period) moved the fish about 48 cm in the 10 s shown here, while its
heading drifted by about 17°. This was before the bands were painted, so the tracker followed the
dark outline of the hull instead.

### Results so far: turning (2026-12-20)

All runs used the same stroke: psi 5 ± 10°, theta 8 ± 16°, roll centered at 10°.

| Period | `fast_fraction` | Turn rate (deg/s) | Turn radius (m) |
|---|---|---|---|
| 0.5 s | 0.5 (even) | 1.3 | 6.2 |
| 0.7 s | 0.5 (even) | 2.7 | 2.3 |
| 0.7 s | 0.35 | 3.2 – 4.4 | 1.2 – 1.8 |
| 0.8 s | 0.3 | 5.5 – 6.4 | 0.8 – 1.1 |

![Path and heading of the fish for an even and an uneven beat](Code/fish_tracking/figures/turn_paths.png)

The slower, more uneven beats turned the fish fastest. These results are preliminary: they cover one
direction only, and no even beat was run at 0.8 s, so the effects of the period and of the uneven
stroke can't be told apart yet. See [`turn_rates.png`](Code/fish_tracking/figures/turn_rates.png).

## Known limitations

- Leg angles are not clamped, and the IK does not check that a pose is reachable. Large tilts can
  drive a leg into its limit switch.
- With the joystick or CSV playback, roll defaults to 0° instead of the 90° center.
- A limit switch that is already pressed at startup gives a bad home for that leg.
- Homing does not watch the leak sensor.

## More detail

Each code folder has a longer technical guide written for maintainers:
[`Code/Python/.agents`](Code/Python/.agents) for the robot and
[`Code/fish_tracking/.agents`](Code/fish_tracking/.agents) for the tracker.

## Credits

Built by **Dror Kosowsky-Sachs** at the University of Maryland (UMD) Hydrodynamics Lab.

- **Professor Cecilia Huertas-Cerdeira**, faculty advisor
- **Adhiraj Mukhopadhyay**, graduate student, who advised on much of the project
- The **ASPIRE scholarship**, which funded the summer work with a stipend
