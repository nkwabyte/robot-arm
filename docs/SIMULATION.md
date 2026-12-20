# 3D simulation (Webots)

Decision D24 in [HARDWARE_BUILD.md](HARDWARE_BUILD.md): the full robot and workbench are simulated in **Webots R2027a**. The Webots backend will sit where the 2D `SimWorld` sits (`main/hardware/sim.py`), so the real vision, mission, IK and safety code drives the simulated robot.

![Workbench world in Webots](cad/webots_workbench.png)

![The robot on the desk in Webots](cad/webots_robot.png)

## Status

| Step | What | State |
|---|---|---|
| 1 | Install Webots, smoke test | Done 2026-12-20 (sample e-puck world ran) |
| 2 | Workbench world: desk, metal top, raised spot-map plate, radiator, 12 vials with physics | **Done 2026-12-20** |
| 3 | Robot model: chassis, 4 wheel motors, arm joints, gripper, cameras, P1–P4 edge sensors, P5, HC-SR04 | **Done 2026-12-20** |
| 4 | Webots backend: `run.py --webots` (camera frames into the real pipeline, commands out to motors and servos) | **Done 2026-12-20** |
| 5 | Missions: desk → plate pick-and-place, and clearing vials off the plate. **Blocked on the arm calibration** (see below) | Next |
| 6 | Checks (reach onto the plate, edge stops, tipping) and a demo video | — |

## Files

| Path | What |
|---|---|
| `data/sim/workbench_geometry.json` | Export from the Fusion "Workbench" file: every user parameter plus each body's bounding box (model mm: x right, y from the desk front edge toward the radiator, z up; origin = desk front-edge centre on the floor) |
| `tools/sim/build_webots_world.py` | Generates the world from that export. **The world is generated — don't edit it by hand.** |
| `sim/webots/worlds/workbench.wbt` | The generated world (Webots ENU, same axes, metres) |
| `sim/webots/worlds/textures/` | `spot_map.jpg` (the engraved map over dark cast steel, mapped onto the plate's top face) and `vial_label_1…12.png` |
| `sim/webots/controllers/world_check/` | Headless supervisor: vials settle on the desk, then a drop test on pink spots 1, 3, 6, 9, 11 round the column cut-out |
| `data/sim/robot_geometry.json` | Export from the Fusion "robot" file: user parameters, every body's bounding box (model mm: x forward, y left, z up; origin = chassis centre on the ground), appearance, and the arm joints |
| `data/sim/robot_meshes_index.json`, `sim/webots/protos/meshes/` | One binary STL per visible body (56, model mm), exported from Fusion, and which body each belongs to |
| `tools/sim/build_webots_robot.py` | Generates the robot PROTO from those. **Generated — don't edit `FefRobot.proto` by hand.** Masses, motor limits and sensor specs are constants at the top |
| `sim/webots/protos/FefRobot.proto` | The robot (`DEF ROBOT FefRobot` in the world, controller `fef_robot`) |
| `sim/webots/controllers/fef_robot/` | The robot's controller = the hardware bridge (virtual UNO, virtual PCA9685, camera streams), see below |
| `main/hardware/webots.py` | App side of the bridge: config overrides, `WebotsPCA`, the front-camera floor calibration |
| `tools/sim/run_webots.sh` | Rebuild and open the world in Webots (real time); `--headless` for tests |
| `tools/sim/webots_bridge_test.py` | Drives the live simulation with the app's own `ArduinoLink`, `ArmController`, `CameraManager` |
| `sim/webots/controllers/robot_check/` | Robot self-test (runs as the robot, with supervisor rights to read its true pose) |
| `sim/webots/controllers/snapshot/` | Supervisor that saves the 3D view (`SNAPSHOT_VIEW` = eye and target point) |
| `tools/sim/check_webots_world.sh` | Rebuild robot + world, run all checks (`snapshot` argument also refreshes both pictures above) |

Controllers run on the project's Python (`.venv`, 3.11) through each controller's `runtime.ini`.

## How the workbench is modelled

- **Desk top and raised plate:** exact outline, including the half-disc cut-out (column radius + 5 mm) where they meet the column. Collision uses conservative boxes in thin strips that never cover the cut-out, so a vial on the pink-spot arc is supported. The plate stands 50 mm above the desk on four M10 rods.
- **Spot map:** UV-mapped 1:1 onto the plate (image top edge = the column side). The pink drop spots land on the arc round the column.
- **Vials:** free bodies at the Fusion positions (3 rows × 4 at 250 mm), Ø 28 × 58 mm glass, 14 mm cap, liquid, white label band, and a number label facing the desk front.
  - Mass 36 g (ASSUMED until weighed), centre of mass 26 mm up.
  - Friction 0.6 against the desk and plate, 0.4 vial to vial (ASSUMED).
  - Simulation step 8 ms.
- **Frame, shelf, radiator:** the frame and shelf are plain boxes. The radiator drum (Ø 800 mm) and column (Ø 400 mm) are cylinders, as in Fusion.
- **Surfaces:** brushed aluminium (Webots `BrushedAluminium`) for the desk top. The background is the "empty office" environment.

## How the robot is modelled

Kinematic tree, all joints at 0 = the Fusion build pose (upper arm vertical, forearm level, jaws open):

```
chassis (decks, bumper, outriggers, electronics, base servo)
 ├─ wheel hinges M1 FL, M2 RL, M3 RR, M4 FR      axis +y, + = roll forward
 └─ base hinge (yaw, +z, ±80°)                    at (62, 0, 162.9) mm
     └─ turntable + shoulder servo
         └─ shoulder hinge (+y)                   at (92, 0, 197.4) mm
             └─ upper arm (105 mm) + elbow servo
                 └─ elbow hinge (+y)              at (92, 0, 302.4) mm
                     └─ forearm + gripper servo + wrist camera
                         └─ jaw L / jaw R sliders (0–12 mm each, inward)
```

| Device (Webots name) | Model | Notes |
|---|---|---|
| `M1`…`M4` + `M1 sensor`… | TT motor, 1:48 | max 21 rad/s (~200 rpm), 0.15 N·m. Raised from the 0.08 N·m datasheet stall torque: with 0.08 the skid-steer scrub stalled the wheels and the robot turned at 52°/s instead of the configured 85°/s |
| `base`, `shoulder`, `elbow` + `… sensor` | MG996R | max 6.2 rad/s (0.17 s/60°), 1.0 N·m |
| `jaw L`, `jaw R` + `… sensor` | Gripper servo, modelled as two sliders | 0 = open (40 mm gap), 12 mm = closed to 16 mm; 8 N each. **Simplification**: the real gripper is one servo |
| `cam front` | ESP32-S3-CAM (OV5640), 640×480, 60° | **Mount ASSUMED** (not in the Fusion model): front edge of deck 2, 132 mm up, tilted 20° down |
| `cam wrist` | ESP32-S3-CAM camera module, 640×480, 60° | Under the gripper on the cradle, looking straight down |
| `P1 FL`, `P2 FR`, `P3 RL`, `P4 RR` | M12 NPN proximity, facing down | Reads mm to the surface below, 20 = nothing within 20 mm (desk edge). The driver will turn this into the real sensor's on/off |
| `P5 COL` | M12 NPN proximity, forward | Same, 20 mm range |
| `HC-SR04` | Ultrasonic, forward | Sonar, 2–400 cm, reads cm, 15° aperture, 5 rays |

- **Visuals:** the Fusion meshes with their Fusion colours. The wrist camera cradle's STL comes out of Fusion without its rigid-joint placement, so the generator moves any mesh whose extent doesn't match its Fusion bounding box back onto it.
- **Collision:** boxes from each part's bounding box (decks, bumper, outriggers, power bank, adapter, base servo, motors; each arm link's parts). Wheels are cylinders.
- **Mass:** estimates per part, total 1.74 kg (the Fusion tipping check used 1.82 kg including a 30 g vial and a heavier arm estimate). The power bank, 400 g, dominates.
- **Contact:** wheel rubber on the desk, friction 0.7, stiff contact (softCFM 1e-5); gripper on vial glass, friction 1.2 (ASSUMED). Direction-dependent (asymmetric) wheel friction was tried for the skid-steer scrub and stopped turning completely, so it isn't used.
- **Desk collision:** one seamless box from the front edge to the start of the column notch, overlapping strips round the notch. The first version was all 13 mm strips; an edge-sensor ray landing on a seam read "no desk" and caused false edge stops.
- **Joint angles vs `main/hardware/ik.py`:** base = −geometric base angle, shoulder = 90° − geometric shoulder, elbow = geometric elbow − 90°. Step 4 maps servo degrees through `config.json → arm.ik` offsets and signs to these.
- **Start pose:** centre of the desk, 450 mm from the front edge, facing the vials (`ROBOT_START` in `build_webots_world.py`).

## Check results (2026-12-20)

`tools/sim/check_webots_world.sh`:
- **Settling:** all 12 vials settle with 0.00 mm drift and 0.0° tilt. They only drop the 0.5 mm spawn gap.
- **Plate drop test:** vials placed on pink spots 1, 3, 6, 9 and 11 rest on the plate, within 0.5 mm of its top face and tilted under 0.2°.
- **Robot self-test** (`/tmp/robot_check.txt`), all OK:
  - Rests on its four wheels, level (tilt 0.00°). The edge sensors read 2 mm to the desk; the HC-SR04 sees the first vial row at 90 cm.
  - Straight drive, 2 s at 8 rad/s: 523 mm (520 ideal), heading drift −0.1°.
  - Turn in place, 1.5 s at ±6 rad/s: 161°, the centre wanders 110 mm. Skid steering scrubs, as on the real robot.
  - Arm: base +30°, shoulder +40°, elbow −20° all reached within 0.1°; the chassis stays level (the arm doesn't tip it).
  - Jaws close 10 mm each and reopen.
  - Desk edge: creeping toward the front edge at ~10 cm/s, the first edge sensor to see "no desk" stops the robot with the front wheels still 24 mm from the edge.

## Running the app against Webots (step 4)

```bash
tools/sim/run_webots.sh          # Webots window, simulation running in real time
.venv/bin/python run.py --webots # in another terminal: the normal app, web page and all
```

`--webots` uses the **real-robot code paths**; only the transport changes:

| Real robot | In Webots (`fef_robot` controller) | App side |
|---|---|---|
| Arduino UNO over USB serial | Virtual UNO on TCP 5760 with the same protocol, stop rules and events as `robot.ino` 2.1: `DRV` timing, 10 ms PWM ramp, obstacle limit, `EDGE` / `CONTACT` stops and refusals, 3 s comms timeout, `PRX` mask, `STATUS?` | Unchanged `ArduinoLink`, port `socket://127.0.0.1:5760` |
| PCA9685 on I2C | TCP 5761: `SRV <channel> <degrees>` | `WebotsPCA` (`main/hardware/webots.py`) |
| ESP32-S3-CAM UVC cameras | MJPEG streams on `http://127.0.0.1:8765/front.mjpg` and `/wrist.mjpg`, 15 fps | Unchanged `CameraManager`; the wrist camera is enabled |
| Floor calibration (`tools/calibrate_ik.py`) | — | Computed exactly from the simulated front camera's pose (`front_camera_p2w`) |

The memory database is in-memory (the robot's `data/robot.db` is never touched), and the dashboard's `sim_truth` shows the true pose from the simulation.

How the hardware is modelled in the bridge:
- **Wheels:** PWM → wheel speed scaled so that `drive.speed` gives `drive.forward_cm_per_s` (14 cm/s). Wheel acceleration is capped at 1.2 m/s². With full torque straight away the chassis rocked on its contacts and the rear edge sensors lifted past 4 mm. PWM 0 = `RELEASE`: the motor coasts against 0.02 N·m of gearbox drag, and the next ramp starts from the measured wheel speed. `MAP` and `TRIM` are accepted and ignored, because the simulated motors are wired and matched correctly.
- **Edge sensors P1–P4:** "metal" when the steel is within 4 mm (LJ12A3-4 range); they sit 2 mm above the desk.
- **Column sensor P5:** "metal" when the face is within 4 mm of the radiator column, computed from the column's position. An inductive sensor ignores glass, so vials don't trigger it.
- **HC-SR04:** sonar reading, firmware-style filtering, `null` beyond range.
- **Supply:** `batt_adc` is fixed at the 20 V PD bus.
- **Arm:** servo degrees → joint angles through `config.json → arm.ik` (offsets, signs; see the mapping above). Gripper: `gripper_open` → jaws open, `gripper_closed` → 12 mm in each.
- `FEF_ARM_POSE` = a pose name or `b,s,e,g` sets the arm's pose at simulation start (default `home`).

### Results (2026-12-20)

`tools/sim/webots_bridge_test.py`, all OK:
- **UNO:** answers as firmware 2.1; the proximity mask from config (31) is applied and all four edge sensors read metal.
- **Drive:** `drive.speed` for 1.5 s gives 20.8 cm (config: 21.0). `turn_speed` for 1 s gives 90.5° right and 90.5° left (config: 85°/s); the centre wanders 9 cm while turning.
- **Short pulses** (the app's 250 ms `forward` / `turn right`): 3.3 cm against 3.5 cm dead-reckoned, 20.5° against 21.2°.
- **Cameras:** both stream at 15–16 fps. The front camera model matches the image to about 1 px (ten vial caps checked).
- **Table edge:** driving at the front edge stops with `EDGE` (robot centre 9.4 cm from the edge, front wheels about 3 cm from it). Forward is then refused with `EDGE`; reverse is allowed.
- **`run.py --webots`:**
  - starts the vision models and drives with typed commands
  - sends the dashboard the true pose
  - the vial YOLO pipeline runs at about 14.5 fps
  - at the desk edge the app's safety layer refuses forward and turns with its normal messages

### Finding: the config arm poses don't fit the modelled arm

The servo poses in `config.json → arm.poses` and the `arm.ik` offsets/signs are still placeholders (`ik.py`: "MEASURE these on the real arm"). On the Fusion arm they give:

![Config arm poses on the modelled arm](cad/webots_arm_poses.jpg)

- `home` stretches the arm forward and down, right in front of the front camera.
- `pick_reach` (shoulder 175°) folds the upper arm back into the chassis.
- `arm.ik.base_height_cm` is 12, but the shoulder pivot on the model is at 19.7 cm. `shoulder_fwd_cm` (3), `upper_arm_cm` (10.5) and `forearm_cm` (15) match the model.

Steps 5–6 need poses that work on this arm. They can come from the real arm's calibration (`tools/calibrate_arm.py`), or from the model until the arm is built.

## Updating after lab measurements

Change the parameters in the Fusion "Workbench" or "robot" file, then:
1. Re-export `data/sim/workbench_geometry.json` and/or `data/sim/robot_geometry.json` + the robot STLs (Fusion scripts: user parameters, body bounding boxes, joints; one STL per visible body).
2. Weigh the parts and correct `MASS_G` in `tools/sim/build_webots_robot.py`. Fix the front camera mount (`FRONT_CAM_MM`, `FRONT_CAM_TILT_DEG`) once it is fitted.
3. Run `tools/sim/check_webots_world.sh snapshot`.

## Notes / gotchas

- Webots on macOS: only ad-hoc signed, so it has a one-app Gatekeeper exception (see D24).
- A supervisor that calls `simulationQuit` loses its last stdout lines. The check controller also writes to `/tmp/world_check.txt`.
- Textures must be power-of-two sized, or Webots rescales them with a warning.
- Webots draws every robot camera as an overlay in the 3D view. The check script writes a per-world `._<world>.wbproj` with `renderingDevicePerspectives: FEF robot:cam front;0;1;0;0` (first field 0 = hidden) before each snapshot.
- `FEF_ARDUINO_PORT`, `FEF_SERVO_PORT`, `FEF_CAMERA_PORT` move the bridge ports. Only one simulation with the `fef_robot` controller can run at a time; a second one logs "cannot open the bridge ports" and its robot stays idle (the world and snapshot checks don't need it).
- Light slider joints oscillate. The jaws are 40 g with joint damping 2 so they settle.
- Use the full `https://raw.githubusercontent.com/cyberbotics/webots/R2027a/...` EXTERNPROTO URLs, as Webots' own sample worlds do. With `webots://`, Webots logs "changed by fallback mechanism" errors.
