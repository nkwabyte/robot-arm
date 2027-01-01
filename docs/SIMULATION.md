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
| 5 | Missions: desk → plate pick-and-place, and clearing vials off the plate. Arm poses now derived from the model (see below); one scripted pick → carry → place passes | Next |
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
| `data/sim/robot_meshes_index.json`, `sim/webots/protos/meshes/` | One binary STL per visible body (72 with the enclosure, model mm), exported from Fusion, and which body each belongs to |
| `tools/sim/fusion_export_robot.py` | Fusion script: every visible body as STL (in its component frame) plus the matrix to the model frame, to `/tmp/robot_stl/` |
| `tools/sim/import_fusion_robot.py` | Moves those STLs into the model frame and rewrites the mesh index and the body list in `robot_geometry.json` (parameters and joints kept) |
| `tools/sim/build_webots_robot.py` | Generates the robot PROTO from those. **Generated — don't edit `FefRobot.proto` by hand.** Masses, motor limits and sensor specs are constants at the top |
| `sim/webots/protos/FefRobot.proto` | The robot (`DEF ROBOT FefRobot` in the world, controller `fef_robot`) |
| `sim/webots/controllers/fef_robot/` | The robot's controller = the hardware bridge (virtual UNO, virtual PCA9685, camera streams), see below |
| `main/hardware/webots.py` | App side of the bridge: config overrides, `WebotsPCA`, the front-camera floor calibration |
| `tools/sim/run_webots.sh` | Rebuild and open the world in Webots (real time); `--headless` for tests |
| `tools/sim/webots_bridge_test.py` | Drives the live simulation with the app's own `ArduinoLink`, `ArmController`, `CameraManager` |
| `tools/sim/webots_guard_test.py` | The whole app in-process against the simulation: the vial keep-out stops drives short of vials the sonar misses; the wrist-camera grasp check centres on off-target vials and abandons a far-off one |
| `tools/sim/webots_vial_safety_test.py` | Stress test: drives at a standing vial (straight and off-centre) and grasps vials placed off the IK target; prints a grasp-error map |
| `tools/sim/webots_arm_test.py` | Picks vial 4 off the desk with the app's `ArmIK` / `ArmController`, carries it round the grid and places it on the plate (true pose and vial position from the simulation; `-v` traces the driving) |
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
| `M1`…`M4` + `M1 sensor`… | TT motor, 1:48 | max 21 rad/s (~200 rpm), 0.15 N·m. Raised from the 0.08 N·m datasheet stall torque: at 0.08 the skid-steer scrub stalls the wheels and turns drop to about 50°/s, unevenly left and right |
| `base`, `shoulder`, `elbow` + `… sensor` | MG996R | max 6.2 rad/s (0.17 s/60°), 1.0 N·m |
| `jaw L`, `jaw R` + `… sensor` | Gripper servo, modelled as two sliders | 0 = open (40 mm gap), 12 mm = closed to 16 mm; 8 N each. Hard stops 1 mm past that range (D42). **Simplification**: the real gripper is one servo |
| `cam front` | ESP32-S3-CAM (OV5640), 640×480, 60° | **Mount ASSUMED** (not in the Fusion model): front edge of deck 2, 132 mm up, tilted 20° down |
| `cam wrist` | ESP32-S3-CAM camera module, 640×480, 60° | Under the gripper on the cradle, looking straight down |
| `P1 FL`, `P2 FR`, `P3 RL`, `P4 RR` | M12 NPN proximity, facing down | Reads mm to the surface below, 20 = nothing within 20 mm (desk edge). The driver will turn this into the real sensor's on/off |
| `P5 COL` | M12 NPN proximity, forward | Same, 20 mm range |
| `HC-SR04` | Ultrasonic, forward | Sonar, 2–400 cm, reads cm, 15° aperture, 5 rays |

- **Visuals:** the Fusion meshes with their Fusion colours (lab white, charcoal and teal since v9). Fusion writes each STL in its component frame; the export carries the placement matrix, which the import applies. The wrist camera cradle is modelled beside the arm in Fusion, so it keeps its stored box and the generator moves its mesh onto it.
- **Wheels:** each wheel is a tyre and a hub mesh on one hinge (30 g together); collision is still a 65 × 26 mm cylinder.
- **Collision:** boxes from each part's bounding box (decks, bumper, outriggers, power bank, adapter, base servo, motors; each arm link's parts). Wheels are cylinders.
- **Mass:** estimates per part, total 1.89 kg (no counterweight or ballast since D43) (the Fusion tipping check used 1.82 kg including a 30 g vial and a heavier arm estimate). The power bank, 400 g, dominates.
- **Contact:** wheel rubber on the desk, friction 0.7, force-dependent slip 0.02 m/s per N, stiff contact (softCFM 1e-5); gripper on vial glass, friction 1.2 (ASSUMED). Direction-dependent (asymmetric) wheel friction was tried for the skid-steer scrub and stopped turning completely, so it isn't used.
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
  - Turn in place, 1.5 s at ±6 rad/s: 156° with the enclosure (168° without), the centre wanders 86 mm. Skid steering scrubs, as on the real robot.
  - Arm: base +30°, shoulder +40°, elbow −20° all reached within 0.1°; the chassis stays level (the arm doesn't tip it).
  - Jaws close 10 mm each and reopen.
  - Desk edge: creeping toward the front edge at ~10 cm/s, the first edge sensor to see "no desk" stops the robot with the front wheels still 24 mm from the edge.

## Running the app against Webots (step 4)

One command does both (Webots window, then the app; closing Webots or Ctrl-C stops both):

```bash
scripts/ops/webots_sim.sh                  # --console, --pose <name|b,s,e,g>, --headless, --webots-only, --port, --token
scripts/dev/webots_check.sh                # all headless checks with a PASS/FAIL summary (--snapshot refreshes the pictures)
```

Or by hand, in two terminals:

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
- **Drive:** `drive.speed` for 1.5 s gives 20.7 cm (config: 21.0). `turn_speed` (180, with the enclosure) for 1 s with the arm at `home` gives 85.0° right and 85.1° left (config: 85°/s); the centre wanders 6 cm while turning.
- **Short pulses** (the app's 250 ms `forward` / `turn right`): 3.3 cm against 3.5 cm dead-reckoned; turns 19.1° against 21.2° (the wheels' spin-up costs about 2° per pulse).
- **Cameras:** both stream at 15–16 fps. The front camera model matches the image to about 1 px (ten vial caps checked).
- **Table edge:** driving at the front edge stops with `EDGE` (robot centre 9.4 cm from the edge, front wheels about 3 cm from it). Forward is then refused with `EDGE`; reverse is allowed.
- **`run.py --webots`:**
  - starts the vision models and drives with typed commands
  - sends the dashboard the true pose
  - the vial YOLO pipeline runs at about 14.5 fps
  - at the desk edge the app's safety layer refuses forward and turns with its normal messages

### Arm poses derived from the model (2026-12-20)

The `config.json` arm values were placeholders (`home` stretched the arm in front of the front camera, `pick_reach` folded the upper arm into the chassis, `base_height_cm` 12 against 19.7 on the model). They are now taken from the Fusion arm, so the simulation and the real robot use the same numbers:

| Value | Was | Now | From the model |
|---|---|---|---|
| `ik.base_height_cm` | 12 | **19.74** | shoulder pivot height above the floor (197.4 mm) |
| `ik.shoulder_fwd_cm` / `upper_arm_cm` / `forearm_cm` | 3 / 10.5 / 15 | same | shoulder 30 mm ahead of the base axis; pivots 105 mm apart; 150 mm elbow pivot → fingertips |
| `ik.shoulder` offset / sign | 90 / −1 | **110 / −1** | servo 110° = upper arm vertical (the build pose); 20° = folded back, 170° = 60° below level |
| `ik.elbow` offset / sign | 160 / −1 | **180 / −1** | servo 90° = forearm level with the upper arm vertical (build pose); the forearm hangs straight down at the pick |
| `limits.shoulder` / `limits.elbow` | 20–175 / 20–160 | **15–170 / 10–170** | joint ranges the model clears without hitting the chassis |
| `ik.grasp_z_cm` | 3 | **3.2** | the jaw pads' centre on a 58 mm vial (below the cap) |
| `ik.place_z_cm` | — | **5.5** | new: height of the place surface (the plate top) above the desk. `do_place` adds it to the grasp height |
| `look_pose` | 90/100/120/35 | **90/20/90/35** | arm upright, out of the front camera's view |

Servo poses (base, shoulder, elbow, gripper):

| Pose | Servos | What it is |
|---|---|---|
| `home` | 90, 20, 90, 60 | upper arm back, forearm level: out of the camera's view |
| `carry` | 150, 50, 30, 100 (base was 90 until D44) | upper arm 60° up, forearm hanging: vial held upright 10.6 cm off the desk, turned 60° to the right so it is out of the front camera's view (D44) |
| `pick_ready` | 90, 85, 68, 35 | open, 6 cm above the grasp point |
| `pick_reach` | 90, 118, 98, 35 | jaws round a desk vial 13.4 cm ahead of the base axis, forearm vertical |
| `place_ready` | 90, 59, 50, 100 | vial 4 cm above the plate |
| `place_reach` | 90, 85, 65, 100 | vial base on the plate, 12.5 cm ahead of the base axis |

![Model-derived arm poses](cad/webots_arm_poses.jpg)

All six clear the chassis and the bumper. In `carry` the front camera sees the whole desk and plate edge (since D44 also while holding a vial).

`tools/sim/webots_arm_test.py` runs the full sequence through the app's IK (as `do_pick` / `do_place` with a target point). Result: **ALL OK**.
- The robot stopped with the vial 13.6 cm ahead and 3.6 cm to the side; the base yaw (75°) took up the side offset.
- The vial lifted to 10.6 cm with 3° tilt and stayed held while the robot drove 70 cm round the grid.
- The robot's front stopped 1 cm short of the plate edge. The vial was placed 4.5 cm in from the edge, standing (tilt 0.1°) on the plate top at 5.5 cm.

### Turn speed and the arm pose (2026-12-20)

With the new `home` the robot turned on the spot at 65°/s instead of the configured 85°/s. Measured in Webots, turning 1 s each way with the arm held in different poses:

- **Not the motors:** all four wheels spun at the commanded speed, and four times the motor torque changed nothing.
- **Not the height of the arm:** what decided it was how far the centre of mass sits ahead of the chassis centre. Below about 32 mm ahead (`home`, `carry`, `look`, arm folded) it turned at 64–66°/s; above about 34 mm (arm reaching forward, like the old placeholder `home`) at 86–91°/s, with nothing in between.
- **Why:** the chassis is nearly square (13.4 cm track, 13.2 cm wheelbase), so in a skid-steer turn every wheel has to scrub sideways. Weight far forward lightens the rear wheels and they scrub easily. ODE's friction model (a "pyramid", capped separately in two directions) turned that into an on/off switch.

The fix:
- **Wheel slip** (`WHEEL_FDS` in `tools/sim/build_webots_world.py`): force-dependent slip 0.02 m/s per N on the wheel–desk contact. The tyres creep under side load as rubber does, and the turn rate now changes smoothly with the arm pose. Straight driving is unchanged (20.7 cm in 1.5 s).
- **`drive.turn_speed` 140 → 172** (PWM): turns with the arm at `home` are back at 85°/s, matching `drive.turn_deg_per_s`.

| Arm pose | Turn rate at `turn_speed` 172 |
|---|---|
| `home` | 85°/s |
| `look` | 84°/s |
| `carry` | 81°/s |
| forearm folded down (110, 20) | 78°/s |
| `pick_ready` | 94°/s |
| arm reaching forward (70, 90) | 98°/s |

The table was measured before the enclosure. The enclosure adds 135 g, mostly behind the arm (the lid), which slowed the `home` turn to 80°/s; `turn_speed` is now 180, which gives 85°/s again. Expect the other poses to have shifted by a similar few degrees per second.

So a dead-reckoned turn can be off by up to about 10% when the arm isn't at `home`; the mission's camera checks correct this. If that ever matters, a per-pose rate (or a gyro) would remove it.

What this means for the real robot:
- `turn_speed` and `turn_deg_per_s` are still placeholders. Measure the pivot rate with the arm at `home` (`tools/hardware/wiring_test.py`) and expect it to change with the arm pose there too.
- The datasheet TT torque (0.08 N·m) may not be enough: in the sim it stalls turns at about 50°/s, unevenly left and right. If the real robot turns slowly or lopsidedly on the desk, that's the likely cause (motor voltage from the HW-130 shield, or wheel grip).

What this means for the real robot:
- The arm must be assembled at the build pose (upper arm vertical, forearm level) with the shoulder servo at 110° and the elbow at 90°. Otherwise re-measure the offsets with `tools/calibrate_arm.py`.
- The robot can place only about 5 cm in from the plate's front edge: the bumper meets the plate edge (the plate is 5 cm above the desk, and the bumper reaches 5.2 cm). Placing on the spot-map nodes round the column needs the robot at the column's notch, not at the front edge. That is a step 5 mission question.
- With the forearm vertical, the arm wants the vial centre 13.4 cm ahead of the base axis. The ultrasonic face is then 8.6 cm from the vial front, close to `mission.pick_distance_cm` (9), so that value was left alone. The IK covers the 0.4 cm difference.

## Vial safety (2026-12-20)

The real vials hold hazardous chemicals, so any vial that is touched, pushed, tipped or dropped counts as an accident in the simulation.

**Monitor.** `fef_robot` watches all 12 vials every 32 ms:
- **TOUCHED:** contact from anything other than the gripper jaws, i.e. the robot body, the arm or another vial. Jaw contacts are told apart by geometry, because Webots reports every contact against the whole robot.
- **PUSHED:** a standing vial slides more than 3 mm, or more than 10 mm while the jaws close on it.
- **TIPPED:** a vial tilts more than 10°.
- **DROPPED:** a vial falls faster than 0.6 m/s.
- **FELL OFF:** a vial ends up below the desk top.

Events are logged, readable with `SAFETY?` on port 5761, and shown in the app's `sim_truth.vial_safety`. The bridge test and the arm test fail on any event.

**Findings** (`tools/sim/webots_vial_safety_test.py`):

| Risk | Result | Status |
|---|---|---|
| Driving into a vial | The HC-SR04 stopped the robot 4 cm short of a vial dead ahead. With the vial 3, 6, 9 or 12 cm off the centre line, the robot drove into it every time, pushing it and at 9 cm tipping it. The sonar cone covers only the middle of the 21 cm bumper, and P5 is inductive, so it does not see glass | **Guarded:** vial keep-out (below) |
| Grasp aim error | Clean pick only within about ±6 mm sideways and −6 / +3 mm along the arm. Outside that the jaws shove or tip the vial: they hold the top 4 cm of the vial (the jaw carrier stops the cap 6 mm short), above its 2.6 cm centre of mass | **Guarded:** wrist-camera grasp check (below) |
| Pick aimed at the vial's front edge | `mission._s_pick` aimed the IK at the box's bottom-centre, the vial's nearest floor point, 1.4 cm short of its axis. That error was in the HIT/MISS row | **Fixed:** the target is moved out by `mission.vial_radius_cm` (1.4) |
| Carrying over other vials | The held vial's base rides at 10.6 cm; vial tops are at 7.2 cm | Clear |
| `do_place` on the desk | It always added the plate height (5.5 cm), so a vial set back on the desk fell 6 cm and tipped | **Fixed:** `do_place(surface_z_cm=…)` / `drop` action field (desk 0, default `arm.ik.place_z_cm`) |

### Guard 1: vial keep-out (`main/autonomy/keepout.py`, config `safety.vial_keepout`)

**The map.** Each front-camera frame taken while the wheels are still feeds a vial map in the odometry frame. Each position is the box bottom-centre through the floor homography, moved one radius out to the vial's axis.
- Both vials and "unknown object" detections count. In Webots the embedder demoted the two nearest vials to unknown objects, and a safety map must not drop them.
- A new sighting blocks after 2 hits.
- Vials stay mapped when they leave the camera's view, which ends about 13 cm ahead of the bumper. They are dropped after 20 in-view frames without a sighting, or when picked.

**The check.** Every drive, whether a mission pulse, a manual command or a final approach, goes through `RobotController.drive()`. There the motion is swept in 0.25 cm or 1° steps against the 21.4 × 21.4 cm footprint, grown by the vial radius plus a 3 cm clearance. Ramp-down overrun is added: 1.5 cm or 5°.
- A drive that would come too close is shortened to stop before the vial, or refused as an obstacle, which sends the mission to its detour logic.
- If a vial is already inside the clearance, only moves away from it are allowed.

**Webots result.** Vials stood 6 and 9 cm off the centre line were mapped within 1.3 cm of their true position. A 40 cm forward drive stopped with the bumper 3.6 and 4.2 cm short of them. The same drive without the guard hit them.

**AUTO-mission knock (fixed 2026-12-20).** A full `--autostart` run knocked vial 4 off the desk; a rerun with the first fix knocked over two more. Pose logging (`POSE?` / `SAFETY?`) found three causes:
1. *Blind long drives.* A relocation drive runs as back-to-back 1.5 s pulses, and the map only takes frames 0.4 s after a stop, so it drove 73 cm without updating. **Fix:** in AUTO every pulse waits (up to `map_fresh_s`, 2.5 s) for two front-camera frames taken since the last stop, or is refused.
2. *Odometry drift corrupting the map.* There is no gyro, and short turn pulses turn less than the linear rate says: a 352 ms pulse turned 20–30° (mean 25°), not 30°. After one 360° scan the odometry heading was 57° off, after two it was 122° off, so remembered vials sat in the wrong places. **Fixes:**
   - Turn model `drive.turn_ramp_ms` (80): a pulse of `ms` turns `turn_deg_per_s × (ms − 80) / 920`. A 1 s pulse is still 85°; 352 ms → 25.1°. Measured fit 120–1500 ms within 2°.
   - Every remembered vial carries an uncertainty that grows with each move until the camera sees it again (then it snaps back):
     - bearing: 25 % of each turn
     - distance: 0.1 cm per degree turned (the pivot centre slides), plus 5 % of straight moves, plus the bearing error times the distance driven
   - The sweep checks each vial at every bearing it may be at, with the clearance grown by the distance part.
   - A vial is only forgotten for not being seen where expected while its uncertainty is small.
3. *Pivot sweep.* The pivot centre wanders about 4 cm, so turns get `turn_drift_cm` (4) of extra clearance, and the sweep allows a turn to run 15 % past its command.

Mission changes:
- Scan turns refused by the keep-out are not counted. The scan reverses direction, then backs away (at most 3 times). If it is still blocked, the mission pauses ("boxed in by vials"): move the robot to open space, then resume.
- Relocation only takes a direction that the keep-out allows; the HC-SR04 alone led it into the vial rows.

Result: four full AUTO runs (3–4 min each) and all six `webots_check` checks passed with no vial touched, pushed, tipped or dropped. The missions did not complete a pick, though. The tracker keeps losing the numbered bottle ("Lost sight of bottle N"), which also happened before this fix, and the robot ends paused at a table edge or boxed in.

**Consequence for missions.** The vial grid has 25 cm centres, and a 21.4 cm robot plus 2 × 4.4 cm of clearance needs 30.2 cm. So the robot cannot drive between two vials. Only vials on the outside of the group can be approached: the front row from the front, the outer columns from the side, the back row from behind. The two middle vials, 6 and 7, become reachable once a neighbour is gone. Step 5 must order its picks that way, or the grid needs about 31 cm spacing.

### Guard 2: wrist-camera grasp check (`main/autonomy/grasp_check.py`, config `arm.grasp_check`)

The wrist camera sits under the forearm and looks down only while the forearm is level. In the pick pose the forearm hangs straight down, so the check adds a look step before the descent. `do_pick` (IK and pose fallback alike):
1. Holds the forearm level with the camera straight above the target (`ArmIK.look_above`, camera 7.4 cm along the forearm and 2.85 cm below it, from the Fusion model).
2. Finds the vial cap, a dark disc of the expected size, in the wrist image and converts its pixel offset to cm (pinhole model; the camera height is known from the arm pose).
3. Moves the target onto the cap and looks again, until it is within 3 mm.
4. Squares up: the jaws grip a vertical vial square only at 13.4 cm from the base axis, where the forearm hangs vertical (`ArmIK.vertical_reach`); each cm off adds about 4° of tilt. If the vial is more than 5 mm off that reach, the robot drives the difference (through the keep-out, with the approach stop limit) and looks again.

The pick is abandoned with the jaws open in any of these cases:
- the cap is not found
- the vial is more than 3 cm from where it was expected
- it will not centre
- it cannot be squared up

`required: true` means a real robot without a wrist camera refuses to pick. The 2D `--simulate` link is exempt.

**Webots result.** The vial was stood off the IK target by errors that knocked it over in the stress test: (+0.6, +0.6), (−0.8, −1.0), (0, −1.4) and (+1.0, +1.0) cm. Every time, the check centred to within 1 mm, squared up with 1–2 short drives, picked cleanly and set the vial back down. A vial 4 cm off was abandoned without the jaws closing. The safety monitor recorded no event in any run.

Simulator detail: network camera streams (`http://…`) now go through a newest-frame reader thread. The Webots MJPEG streams buffered seconds of video while unread, so the wrist camera served stale frames right after a camera switch. USB cameras are unchanged.

### Reading vial numbers and keeping the target (fixed 2026-12-20)

AUTO runs kept saying "Lost sight of bottle N" and never reached a pick. Comparing every detection with the true vial positions (`POSE?` / `VIAL?`) found that the bottles were not being lost. The robot was locking onto **wrong numbers**: vial 8 was read as "3", vial 12 as "3", vial 3 as "7", vial 4 as "3" or "1". After turning toward "bottle 3", the next read gave the real number, so "bottle 3" had vanished. A controlled test (each vial alone in front of the robot at 20–90 cm, `VIAL PUT`) gave the causes:

1. **Label crop.** The white-patch finder (`extract_label_crop`) picked the bright liquid instead of the label, which sits low on the simulated vial. The glass was read as "1" or "3" at 0.55–0.85 confidence. Given the real label strip, the same reader was right at 0.9–1.0.
2. **Reading too far away.** Numbers were voted on at any distance, so 70–100 cm reads (6–9 px digits) were confident guesses. `vision.min_digit_px` existed but the vial-detector path never used it.
3. **Embedder.** The look-alike check (`vial_embedder`, built from real vial photos) rejected 49 of 60 simulated vials as "not a vial", although the detector found them in every frame at 0.87–0.95.
4. **Look-back turns.** After a loss, the robot turned by the bearing from before its last turn, and repeated the same turn on the second try, so it overshot by about 30°. The candidate approach matched its target on that stale bearing too, so a target whose tracker ID changed in a turn was never found again.
5. **ID hand-over.** Driving up to a vial pushes it out of the bottom of the frame, and the tracker gave its ID, and its confirmed number, to the vial behind it ("2" on vial 6 while vial 2 was 11 cm away).

Fixes:
- `printed_digits.find_text_crop` locates the dark digit strokes below the cap. `read_vial_crops` reads this crop and the white-patch crop; when both give a number they must agree, otherwise the frame gives no number.
  - Real photos (37 labelled vials): 32 right, 1 wrong (before: 36 right, 1 wrong).
  - Webots crops (77): 71 right, 0 wrong (before: 8 right, 20 wrong).
- `TrackedVialDetector.readable` gates the vote. Digits must be at least `min_digit_px` tall, and the box must not be more than `vision.max_box_height_ratio` (default 1.55) times one vial's height at its floor distance: two vials in one box were read as the wrong one. Each bottle also gets a `readable` flag. The candidate approach stops once the vial is readable instead of driving on to `read_range_cm` (25 cm), where the label is already below the frame.
- A track whose floor distance jumps by more than max(10 cm, 40 %) between frames loses its number.
- `monitor.lost_target` and the candidate approach correct the last bearing for the heading change since the sighting.
- Webots turns the embedder off (`hardware/webots.py`). The world has no distractor objects.

Result: in the live read test every vial confirmed its own number at 30–55 cm, none confirmed a wrong one, and nothing is read from 60 cm. In a full AUTO run the robot found a candidate, drove up, read "bottle 5" correctly, locked on and approached it without losing it. Tests: `tests/test_vial_reading.py`.

**Next blocker: reachability.** Bottle 5 stands in the second row. The gap between front-row vials 1 and 2 (22 cm) is narrower than the robot (21.4 cm) plus its keep-out clearance, so the keep-out correctly refused the drive. The A* detour then retried the same refused turn about every 70 ms until the 60 s approach timeout, and the run ended "boxed in by vials". No vial was touched in these runs.

### Reachable vials first (fixed 2026-12-20)

**Fix:**
- `VialKeepOut.reach_blocker` checks a straight approach before the mission commits. The robot turns to face the vial and drives until its bumper is `pick_distance_cm` from it. If that swept path comes within the clearance of any other mapped vial, the vial counts as blocked.
- SEARCH takes the nearest *reachable* numbered vial. Blocked ones are announced once ("Bottle 6 is behind other vials … picking reachable bottles first") and re-checked on every search, so a back-row vial is chosen once the vial in front of it has been picked.
- TRACK and APPROACH repeat the check as the map fills in. A target that turns out to be blocked is *deferred*, not failed.
- A keep-out refusal during APPROACH no longer starts an A* detour, because the A* grid holds only ultrasonic echoes and the keep-out would refuse the detour too.
- No refused turn is retried every tick any more: detour turns, `_turn_to` in DETECT/TRACK and the approach line-up pulse all stop at the first refusal. A refused detour forward does the same. A failed detour turn counts as an attempt, and RETURN_HOME re-plans after a refused turn.
- When the sweeps run out, the finish message names the bottles that could not be reached.
- Tests: `tests/test_reachability.py`.

**Result (Webots AUTO, 2026-12-20):**
- The robot chose bottle 2 in the front row and reported bottles 1, 5, 6 and 7 as behind other vials.
- 16 keep-out refusals in the run, against one every ~70 ms for a full minute before.
- All 12 vials unmoved and upright.

**Next blocker: the final approach.** The robot stopped about 13.6 cm from bottle 2's surface; the pick needs about 9 cm.

### Final approach and first autonomous pick (fixed 2026-12-20)

Traced in Webots with frame and map timing:

1. **The vial leaves the camera view about 5 cm before the grasp point.** The vial drops out of the frame below about 18 cm camera range. The arm grasps the vial axis 19.6 cm ahead of the chassis centre (`pick_reach` plus the base offset), which is about 14 cm camera range. Vision itself is fast: about 40 ms a frame, 14 frames a second.
2. **The HC-SR04 does not see the vial either.** With the vial 15 cm ahead and 0.9 cm off the sonar axis, it read nothing, or about 41 cm (the vial in the row behind). A 2.8 cm cylinder only echoes when the sonar axis is within a few millimetres of its centre. The ultrasonic "blind approach" therefore never started, the mission declared the target lost, backed off and tried again.
3. **The wrist camera starved the vial map.** ALIGN, PICK, DROP and VERIFY switched the single active camera to the wrist camera. Every AUTO drive pulse waits for fresh front-camera frames for the vial map (D31), so every ALIGN pulse, and the grasp check's 1.2 cm square-up drive, was refused with "vial map not updated since the last move". After four refusals the mission paused.

**Fix:**
- While the target is in view, the mission remembers its floor position. Below the camera view it drives the last centimetres on that position by odometry (`_map_final_approach`), if all of these hold:
  - the vial is lined up within `mission.blind_lateral_cm` (2 cm)
  - it was seen within the last 20 s
  - it was last seen within `blind_range_cm`
  - the remaining distance is no more than 15 cm

  Every pulse still goes through the vial keep-out, which allows down to about 16.6 cm, short of the 19.6 cm grasp point. If the keep-out stops a pulse, the robot backs off and counts an attempt instead of pushing on. The wrist-camera grasp check confirms the vial before the gripper closes.
- The mission keeps the front camera active in every state. The grasp check fetches its own wrist frames (`App._grab_wrist`). This replaces the state-gated wrist camera in ARCHITECTURE.md; DROP and VERIFY read front-camera geometry anyway.
- Near the vial the keep-out refuses even small line-up turns, because the chassis corners swing toward it. A refused line-up turn now continues forward when the sideways offset is within `blind_lateral_cm` (the grasp check centres the rest), instead of deferring the vial.

**Result (Webots AUTO, 2026-12-20):**
- First autonomous pick: bottle 2 was read, approached and grasped. The grasp check reported "centred to 0 mm", and the vial was lifted 10.6 cm, tilted 2°.
- No other vial moved or tipped.

**Next blocker: transport, boxed in.** With bottle 2 in the gripper, TRANSPORT paused "boxed in by vials". Eventually a vial 34 cm to the side counted as 4.5 cm away, and every turn and reverse was refused.

### Transport: uncertainty model re-measured, retreat after the pick, safe set-down (fixed 2026-12-20)

**Measured.** Odometry was compared with the Webots truth through about 750° of slot-search turning:
- The heading error stayed at or below 3% of the degrees turned (22° at most), with up to about 8° of scatter from one pulse to the next.
- The pivot centre slides about 2.8 cm per 30° pulse, but round a circle, so the position error stayed below 7 cm.
- The uncertainty model was still the D31 one, chosen before the turn model was fixed (then 57° off after one scan). It grew 25% per degree and 0.1 cm per degree, capped at 180° and 40 cm.

**Fix:**
- Keep-out uncertainty from turns (still at least 3× the measured error):
  - heading: 10% of each turn (`unc_turn_frac`), at least 10° after any turn (`unc_turn_min_deg`)
  - position: turning alone adds at most 8 cm (`unc_turn_shift_max_cm`); straight moves still add on top as before
- After a pick the robot backs away 25 cm (`mission.post_pick_back_cm`) along the path it just drove, before searching for the slot. Searching right at the vial row was what boxed it in.
- Setting a vial down when its slot is not found (`_drop_failed`):
  - The robot now places it on the desk at the arm's pick spot, released 0.5 cm above the desk. The bare "drop" used the place poses for the raised plate: Webots reported the vial **dropped from 1.8 cm** (it landed upright).
  - If a mapped vial could be near that spot, the mission pauses holding the vial instead. `VialKeepOut.occupied` treats heading uncertainty as the remembered vial turning round the robot at the same distance, as `check()` does.

**Result (Webots AUTO, 2026-12-20):**
- Bottle 2 was picked, carried through the whole slot search without being boxed in, and set down on the desk: upright, no safety events.
- No other vial moved.

**Next blockers:**
- **Slot 2 is never found, because in this world it cannot be reached** (checked 2026-12-20; details below).
- **Heading error after those searches is real.** About 20° after a failed search, so the map put the set-down vial 52 cm away when it was 32 cm away. A later search turn near vials 2 and 3 (truly about 30 cm away) was correctly refused ("boxed in"). A gyro, or fixing the slot search so it doesn't turn that much, would remove this. The keep-out is not wrong here.
- The vial map keeps duplicate entries of the same vial (seen in the dashboard state). They only add caution.

### Why the slots are never found: the layout puts them out of reach (2026-12-20)

- **Where the slots are.** In vial mode the slots come from the 123-node workbench map, locked onto the front-camera image from at least 4 pink stickers plus blue ones (`WorkbenchOverlay.auto_lock`). In the world, the spot map covers the raised plate (161 × 81 cm, top 5.5 cm above the desk, y = 201–282 cm). The numbered pink slots 1–11 sit on the arc round the radiator column, at the **back** of the plate, about 60–75 cm in from its front edge. The vial grid (y = 120–170 cm) stands between the robot and the plate.
- **What the robot sees.** Front-camera views from beside the grid at y = 150, 175 and 188 cm (new bridge command `ROBOT PUT`) show only the plate's front rows (nodes 714, 713, 712). The pink slots are 60+ cm away at a grazing angle, so the lock never happens.
- **What the arm can reach.** At plate height the IK reaches at most 26.1 cm ahead of the base axis, about 21.6 cm past the bumper, with the arm fully stretched. The robot cannot drive onto the raised plate, so even with the plate edge right at the bumper the slots are 40–55 cm out of reach.
- **Consequence.** TRANSPORT turns on the spot for two full sweeps (about 750°) and then sets the vial down. That costs about 20° of heading error, which leads to the correct "boxed in" stop described above.

**Open (a layout decision):** where the vials go on the real workbench. Either the robot reaches them differently from the model (a ramp onto the plate, slots near the front edge, a different plate height), or the Webots/Fusion layout is wrong (`col_r` and the radiator are marked ASSUMED in `workbench_geometry.json`).

`test_return_home_with_astar_detour` (2D simulator) is still flaky. When the keep-out maps the test's round obstacle as a vial, it refuses the detour turns. The committed code then repeated the refused turn until the test's 120 s timeout. Now RETURN_HOME re-plans after a refused turn and reports "No path home" after 8 tries.

**Still open (hardware or real-robot work):**
- The real-vial reading change (crop agreement) costs some single-frame reads on real photos (32 of 37 instead of 36), and the vote over frames should absorb that. Check it with the real camera. `max_box_height_ratio` (1.55) comes from Webots; measure a single vial's box height against its floor distance on the real camera.
- `cameras.wrist.enabled` is `false` in `config.json`, so with `grasp_check.required` the real robot refuses every pick until the wrist camera is fitted and enabled.
- The cap detector expects a dark cap (HSV value ≤ 90) on the brighter desk. Check it with the real vials and the real wrist camera.
- Check the image directions: `u_sign` / `v_sign`.
- The keep-out only knows what the front camera has detected, and dead reckoning drifts without a gyro. The sides and rear are never seen, so the robot must start with nothing beside or behind it. A gyro (for example an MPU-6050 / BNO055 on the Pi's I²C) would keep the map aligned through turns. Two corner distance sensors (VL53L0X) would give a second, independent layer.
- `drive.turn_ramp_ms` (80) and `turn_deg_per_s` are Webots values; measure both on the real robot (turn 120, 350, 1000 and 1500 ms pulses).
- The bumper (top 5.2 cm) and the outriggers (top 6.2 cm) reach above the plate's underside (5.0 cm), so driving right up to the plate pushes it. Nothing detects the plate edge yet.

> **D39–D42 below are history.** They describe the long telescoping arm, which was retired in D43: the simulation runs the original short arm again (see the D43 section). The D42 fix (stops past the motor range) is kept for the jaws.

### Telescoping forearm in Webots (D39, 2026-12-21, long arm retired in D43): picks still tip vials intermittently (fixed in D42)

- **Robot.** `FefRobot.proto` is rebuilt from the Fusion export: the arm has the long upper arm, an outer forearm stage, an `extend` slider (−0.14…0 m, 32 mm/s, 50 N; 0 = fully extended), the inner stage with the wrist camera, the wrist and the 52 mm jaws. Steel counterweight 1.79 kg; estimated total 3.86 kg. `fef_robot.py` drives the slider from servo channel 5, and `ARM?` also reports `extend_mm`. `robot_check` moves the slider and passes.
- **Fixed on the way.**
  - The Webots wrist turned the wrong way (wrist = −geo).
  - The vial-safety monitor used the old jaw size, so normal gripping was reported as "robot touched the vial". The jaw size now comes from `robot_geometry.json`.
  - The IK changed the forearm length by ±1 cm on almost every step of a descent, which shook the jaws. Each straight run now keeps one length. A length change happens only at the start of a run, in 0.5 cm steps with the fingertips held still. A run that starts at the travel height takes the shortest suitable length; a run that starts lower keeps its current length.
  - After the wrist-camera look pose (forearm fully out), the pick had descended at 45 cm with the elbow folded tight, a pose never clash-checked. The slide was visibly shoved during it.
- **Results.**
  - The guard test's five offset picks and set-downs all passed in two separate runs, then two of them failed in the full suite.
  - `webots_arm_test` (pick, carry, place 60 cm in on the plate) passed once, then failed with vial 4 tipped as the jaws came down.
  - The vial-safety monitor no longer counts jaw contacts as touches, so the tip shows up without a "touched" event first. The jaws are what hit the vial.
- **Suspected cause (not proven).** The cap is 30 mm and the open jaws leave 40 mm, so there is 5 mm each side. In the logs the jaw spacing and the slide position jump by several mm while the arm accelerates: the jaw sliders (8 N) and the forearm slider (50 N) are pushed by the arm's own motion. Next to check: slower final descent, stiffer jaw/slide motors in Webots (the real L16 holds 250 N static), or a wider jaw opening.
- **Turning.** At 3.86 kg the robot turns 51°/s in place against 85°/s in `config.json` (`drive.turn_deg_per_s`). The config has not been changed: the real TT drive needs measuring.

### Telescoping upper arm in Webots (D40, 2026-12-21, retired in D43)

- **Robot.** A second slider, `upper_extend` (−0.10…0 m, 0 = fully extended), sits between the upper arm's outer stage (arm2) and its inner stage (arm2b, elbow servo). The elbow hinge rides on arm2b. `fef_robot.py` drives it from servo channel 6; `ARM?` also reports `upper_extend_mm`; `robot_check` moves it and folds with both stages retracted. Estimated mass 4.06 kg.
- **Results (fresh-world full suite).** `world_check`, `robot_check`, `webots_arm_test` (pick, carry, place 60.2 cm in on the plate, tilt 0.1°) and `webots_guard_test` (five offset picks and set-downs, 4 cm-off pick abandoned, keep-out stops) all ALL OK, with no vial touched, pushed or tipped. A second `webots_arm_test` run also passed. The D39 runs had failed intermittently, so this needs more repeat runs before it counts as fixed.
- **Test order matters.** Running `webots_guard_test` straight after `webots_arm_test` in the same simulation is invalid: the robot starts next to the raised plate, not at its start spot. In one such run the robot stopped at the plate edge and a vial on the plate tipped, which also matches the open plate-bump issue below. Use `scripts/dev/webots_check.sh`, which starts a fresh world per test.
- **Still failing.** Turning in place: 53°/s against 85°/s in `config.json` (heavier robot; measure the real TT drive before changing the config).

### Ballast box in Webots (D41, 2026-12-21, retired in D43): pick tipping is still intermittent (fixed in D42)

- **Robot.** The solid tail block is replaced by the ballast tray, lid, spacer and 7 steel plates (96 g each); robot ≈4.11 kg.
- **Full suite.** `world_check`, `robot_check` and `webots_arm_test` ALL OK. The turn rate fails (53°/s vs 85°/s). In `webots_guard_test` the vial was lifted every time, but 4 of 5 offset picks were marked FAIL and one set-down touched the vial 71 mm up. The suite log cuts the lines short, so the exact reason is not recorded.
- **Guard test alone, fresh world.** Keep-out stops OK. 4 of 5 offset picks OK. The −0.8 / −1.0 cm pick tipped the vial 10° and it was not lifted. The run ended before the last set-down and the 4 cm abandon test.
- **Conclusion.** The ballast change does not fix the intermittent pick tipping first seen in D39, and it is not the cause either. The tipping stays open and is safety-critical.

### Pick tipping fixed: the jaws were kicked off their end stops (D42, 2026-12-21)

- **Symptom.** About 1 pick in 5 tipped the vial (D39–D41), usually as the open jaws passed the cap.
- **Cause.** Found with a 20 Hz trace of `ARM?` plus the jaws' measured slide (`jaws_at_mm`, new). With the gripper open, the jaws were meant to sit at 0 mm. Every ~2 s, even with the arm standing still, they snapped up to 10 mm inward, faster than their motor can move, then crept back. The snap-in was faster than the jaw motor can drive, so ODE had shoved them; the shoulder twitched at the same moments. Each slider's hard stop was exactly at its motor's end position (jaws 0 / 12 mm, both arm slides fully retracted), so the motor held the joint against its own stop and ODE kicked it off the stop periodically, with "LCP internal error" messages in the log. When a kick came as the jaws passed the 30 mm cap (5 mm clearance per side), a jaw landed on it.
- **Fix.** `build_webots_robot.py` puts every slider's stops 1 mm past its motor range (`STOP_MARGIN`; since D43 only the jaws are sliders). Jaw drift with the gripper open is now 0.0 mm and the logs show no LCP errors.
- **Regression check.** `robot_check` holds the jaws fully open, then fully closed, for 6 s each and fails on more than 0.5 mm drift.
- **Results.** 11 offset picks and set-downs in a row in a standalone loop, then 3 full `webots_check.sh` runs. `world_check`, `robot_check`, `webots_arm_test` and `webots_guard_test` were ALL OK in every run, with no vial touched, pushed or tipped. Only the turn-rate check fails (52°/s vs 85°/s).
- **Real robot.** This was a simulator artefact: real servo-driven jaws do not get kicked like this. The margin is still small (40 mm open gap on a 30 mm cap), and the near pick folds the elbow to ~160°, where joint lag moves the jaws most. A wider jaw opening or a longer `mission.pick_distance_cm` would add safety on the real arm.

### Short arm restored (D43, 2026-12-21)

The long telescoping arm (D37–D40), the steel counterweight and the ballast box (D41) are retired. The simulation runs the original short arm again, as described in "How the robot is modelled" above.

- **Fusion.** The "robot" design is back on the short arm too: version 11 (20 Dec) was promoted to v18. Its bodies match the short-arm export below exactly, and the chassis is unchanged from v17. The long-arm versions v12–v17 stay in Fusion's version history.
- **Robot.** `FefRobot.proto` is rebuilt from the short-arm Fusion export kept in git (commit e9ba9dc): `data/sim/robot_geometry.json`, `robot_meshes_index.json` and the meshes. The arm is base, shoulder and elbow (MG996R), a 105 mm upper arm, a 150 mm forearm and the gripper. Estimated mass is 1.89 kg. The only difference from the e9ba9dc robot is the D42 jaw stop margin.
- **Config.** `config.json → arm` is back to the e9ba9dc values: channels 0–3 and the original poses, limits and IK offsets. The `arm.ballast` check in `settings.validate()` is removed.
- **Controllers.** `fef_robot.py` and `robot_check.py` use whichever arm joints the robot has. With the short arm, `ARM?` has no slide fields, and `robot_check` holds and moves the arm as before D37. The D42 jaw-hold check stays.
- **App code.** The long-arm IK (wrist, both slides) stays in `main/hardware/ik.py`. It is idle because the config has no `wrist`, `extend` or `upper_extend` channels, so pick and place use the hover-then-reach moves again. The long-arm tests in `tests/test_vial_safety.py` skip on this config. The ballast test was removed.
- **Arm test.** `tools/sim/webots_arm_test.py` is back to the short-arm version: it places on the plate front edge (5 cm in), not 60 cm deep.
- **Results (full `scripts/dev/webots_check.sh`).** PASS, all 6 checks OK, with no vial touched, pushed or tipped. The pick lifted the vial 10.6 cm (tilt 1°), it was still held after the drive, and the place left it 4.6 cm in from the plate edge (tilt 0.1°). In the guard test, all five offset picks and set-downs passed, the 4 cm-off pick was abandoned, and the keep-out stops worked. The jaws held at 0 and 12 mm for 6 s with 0.0 mm drift. Turning in place now passes as well: 85°/s, matching `config.json`, because the robot is light again.
- **Back to the old limit.** The short arm reaches only the front edge of the raised plate, which is why the long arm was built. Placing deeper on the plate (the hotspots 60–75 cm in) is not possible with this arm; see "Why the slots are never found" above.

### Front-row placing and simpler click targets (D44, 2026-12-21)

With the short arm, vials go only on the raised plate's **front row** (row 7, nodes 700–714: the green dots 10.8 cm in from the plate edge, 10 cm apart). The automatic mission takes the nearest free spot; a click on the plate snaps to the nearest front-row dot.

**A spot named by the operator is never replaced on the way (2026-12-31).** If the map shows it blocked, or a vial is seen standing on it, the robot keeps the vial, pauses and names the nearest free spot. Resuming tries the asked spot again; selecting another spot first and then resuming goes there. Before this it went to the nearest free spot with only a warning and still reported "complete" (2 of 136 simulated missions; in the one traced, corridor 175, the front camera reported a vial on the empty spot 709 in four frames running: the detector took the printed number 709 and its dot for a vial, score 0.20-0.46 against a threshold of 0.35). A spot the robot chose itself may still change. Boxes that would be less than 1.5 cm high on the plate no longer count as vials (`mission.plate_row.min_stand_cm`; the print measures 0.6 cm, a vial lying down at least 2.3 cm). In 837 pictures of empty spots this removed the 3 false sightings, and it changed none of the 225 pictures with a vial on a spot or beside it. A vial lying across a spot was still missed in 20 of 45 pictures; see the next paragraph. A spot that is already blocked when it is selected is moved to the nearest one, as before: the reply says so, before anything is started.

**The plate must look bare where the vial goes (2026-12-31).** From the side, a vial lying on the plate gives the detector only scraps of cap or label. So the spot check no longer relies on the detector alone: the patch of plate 4 cm to each side of the set-down point and 3 cm before and behind it is cut out of the picture, thin lines and print are removed, and the spot is taken if the brightness left varies by more than 20 levels (`PlateRow.bare`, `mission.plate_row.bare_*`). From close by the patch is below the picture; the robot then cannot tell, and it sets a vial down only if it saw the patch bare on the way in, backing up to look if it did not (at most twice). If the vial hides the spot's mark, or the patch is not bare, it keeps its vial and asks the operator. Settings were chosen on one set of pictures and tested on a fresh one (vials at random angles and places): of 82 pictures with a vial overlapping the set-down place and the mark in view, 71 were flagged, 11 were "cannot tell" and none was called bare; the old check called 76 free. No false alarm in 1008 pictures of empty spots and 307 with a standing vial 10 cm beside the spot. In 9 missions with a vial lying on the asked spot the robot asked every time, holding its vial, and never moved the lying one; with the check off, 1 of 3 set its vial against it. Data: `output/results/paper/lying_vial/`. **Limits:** Webots only; the real plate's shine, scratches and shadows may need another `bare_spread` (too low a value makes the robot ask needlessly, too high misses a vial). It looks at the set-down place only, not at vials lying elsewhere on the plate.

**The printed numbers tell which spot it is (2026-12-31).** The marks look alike and stand 10 cm apart, so with its position 9 cm off the robot lined up with the neighbour, set the vial down there and reported it delivered (moved-back mission 22 of round 6). It now compares the print beside every mark in view with the plate's own artwork (`data/assets/workbench-format-engraved.png`; `PlateRow.identify`, `mission.plate_row.number_*`), all marks in view together, and gives no answer when they are covered or unclear. The numbers correct the position by up to 15 cm (`relocalize_plate(known=...)`, two frames must agree), and the way is planned again. A vial is set down only at a mark whose number was read as the right one; if it cannot be read the robot backs up to look (at most twice), then keeps the vial and asks. Up to 50 cm from the spots one clear number is enough; from there to 64 cm two must be read together; farther off none is read. **Why (2027-01-01, round 7):** the first version had no such limits and had been tested at 30-49 cm only. In 3 of 136 missions it misread the numbers from about 60 cm while backing away after the delivery and moved the believed position by 10, 10 and 60 cm; two of them did not get all the way home. A plain 50 cm limit noticed a robot off course too late (7 of 9 pushed missions delivered). Single numbers can be misread by one spot; two or more were only ever misread by 40-80 cm (700 for 706), which the 15 cm limit refuses. With the rule as it is now, 1,875 pictures gave 1,011 right answers, 6 wrong ones that the limit refuses, and none wrong that would be believed; the rule was chosen on most of these pictures. With the position pushed 8-10 cm off on purpose, 8 of 9 missions delivered, all to the right spot, and 1 stopped among the desk vials before any number was in view; without the check 2 of 3 went to the neighbour. While off course a support rod of the plate can be mapped as a vial and shut the way home; such entries are dropped when the position is put right (`off_by`). Data: `output/results/paper/spot_numbers/`. **Limits:** Webots only. The real plate must carry this print (or `read_numbers` be switched off, which brings the old risk back), and wear, glare or another font need new limits.

**The board says when a move is over (2027-01-01).** The link used to give up 1 s after the commanded time, by the computer's clock. On a busy computer the "move done" came later, and the robot's believed position stayed behind (three missions of round 6). `serial_link.drive` now waits as long as the board's status says "moving", works out a lost end message from the status and the board's own clock, and ignores messages of earlier moves. A move cut short by a stop is counted as far as it ran. With the simulator slowed to about a quarter in bursts, the old code failed 3 of 3 missions and the new one passed 5 of 5. Data: `output/results/paper/late_moves/`. Tests: `tests/test_late_move.py`. Not yet tried on the real UNO.

- **Upright only at the vertical reach.** The arm has no wrist, so a held vial is upright only while the forearm hangs straight down (elbow = shoulder − 20 in servo degrees). At plate height that is 12.5 cm ahead of the base axis; on the desk, 13.4 cm. The bumper (to 5.2 cm high) and the edge-sensor outriggers (to 6.2 cm) cannot pass under the plate (underside 5.0 cm). So the dots themselves (10.8 cm in) can't be reached upright: a run that placed on them released the vial tilted 20°.
- **So each vial is set down in front of its dot.** It goes 6.5 cm in from the plate edge, in line with the dot (`mission.plate_row.place_in_cm`), at the vertical reach. The bumper stays about 1.5 cm off the plate. The controller now refuses any pick or place whose pose would tilt the vial more than 5° (`arm.ik.max_place_tilt_deg`) and keeps holding it. The place moves down upright: first the base turns at carry height, then one straight joint move to the release pose (every upright pose has elbow = shoulder − 20).
- **Finding the plate and the spots** (`main/vision/plate_row.py`):
  - **Dots.** Found by colour, then mapped through the floor homography with a plate-height correction. Within 0.3 cm from 17 to 50 cm away; beyond ~55 cm they blur into the grey.
  - **Plate edge from farther away.** The bottom outline of the dark plate, as the line most outline points agree on (RANSAC), because a vial on the plate splits it and the wall can be the larger dark area. Within 1.6 cm from 20 to 85 cm away.
  - **Confirmation before placing.** Placing needs a free dot seen at the spot in the last 1.5 s. Otherwise the robot holds the vial and pauses. A spot is taken when a detected vial stands within 4 cm of its dot or its place point.
- **Click targets are fixed points.** SELECT OBJECT turns the object's desk position into an odometry point at the moment of the click. The robot drives to it by dead reckoning, and a detection within 6 cm (`mission.click_refine_cm`) only refines it. A few frames without the object no longer end the task with "lost sight of the target". SELECT PLACE snaps to the nearest front-row dot; if the dots are too far to see, it aims at the front row from the plate edge and takes the dot nearest the click once it is close.
- **Carry pose moved to the side.** `arm.poses.carry` is now `[150, 50, 30, 100]`: the old upright carry turned 60° right. Straight ahead, the held vial filled the front camera's view, so the plate and its dots could not be seen while carrying. Lifting it above the view would need the forearm off vertical, which tilted the vial 48° in a test. On the side the vial is 87° out of view, inside the chassis outline (7.1 + 1.4 cm < 10.7 cm half-width), 10.6 cm up, so it passes over standing vials.
- **Keep-out fixes found on the way:**
  - The plate's silver M10 support rods were seen as vials. Mapped vials behind the plate's front edge are now ignored while driving to the plate: the chassis cannot get under the plate to touch them.
  - Frames taken while the arm moves no longer feed the map: the swinging fingers and the lifted vial were mapped as phantom vials on the desk.
  - Boxes far too big for a vial standing at their mapped spot are dropped.
- **Stuck check.** Toward a far plate across a plain desk the picture barely changes, so the stuck check paused the mission. The plate edge coming closer now counts as motion.
- **Results (Webots).**
  - **Click task.** Vial 4 was picked from the desk and placed on the front row in front of dot 700, upright (tilt 0.0°), 5.6 cm in from the edge. Max tilt on the way was 2.1°, no vial event.
  - **Automatic mission.** With vial 8 already on that spot, bottle 4 went to the next free spot, in front of dot 701 (tilt 0.2°, 5.3 cm in). Vial 8 was untouched; max tilt 2.0°, no vial event.

### Click tasks: no more ALIGN timeouts, one-click selection (D45, 2026-12-21)

- **"Timed out in ALIGN" fixed.** The click approach wanted the target within 2.5° of dead ahead, but the shortest turn pulse (120 ms) turns about 10°, so the robot swung left and right until the time ran out. Turns that brought the bumper corner near the target were also refused by the vial keep-out (61 refusals in one logged run). The approach now just brings the object to the arm's upright reach (13.4 cm ahead of the base axis, ±1 cm, which keeps the jaws within 4° of vertical) and lets the arm's base swing to it. The robot turns only when the object is well off to the side (more than 12° while far, more than 40° when close). The fallback aiming (without a calibrated camera) no longer uses a tolerance narrower than one turn pulse.
- **Target refined only from settled frames.** A click target's desk point is now updated only from frames taken while the robot and the arm are still, and never from a box cut off by the bottom of the picture. Mid-drive frames made the point creep toward the robot, and the pick missed ("vial cap not seen under the gripper").
- **No place chosen: set back down upright on the desk.** The object goes down 13.4 cm ahead of the base (the upright reach on the desk), released 0.5 cm up. The old bare drop used the plate's place poses and let the vial fall about 6 cm. If another vial is near that spot, the robot keeps holding it and asks for a place on the plate.
- **One-click selection.** SELECT OBJECT and SELECT PLACE are gone. Click a vial in the camera view to pick it, or click the plate to put it there (snapped to the nearest front-row spot), then GO. Clicks on bare desk are refused with a hint. The status line shows `Pick: …  ·  Place: …`. The unused Drop Bullseye row (numbered-slot drop spots) is hidden; the map's node clicks still set it. A far plate click may now be up to 25 cm beyond the part of the plate edge in view, because vial caps in front of the plate break up its outline; the spot is confirmed from the dots when the robot is close.
- **Results (Webots).**
  - **Vial 3 from the middle of the 4 × 3 grid, no place.** Picked and set back down upright: tilt 0.1–0.3°, max 2.9° on the way, neighbours untouched. This is the case that timed out in ALIGN before.
  - **Open desk to the front row.** Vial 4 was picked and placed in front of dot 700 (tilt 0.1°).
- **Still open: carrying out of a dense grid.**
  - The grid columns are 25 cm apart and the robot is 21.4 cm wide, so there is no lane between them. The robot drives straight toward the chosen spot, the keep-out stops it at the grid, and it fails holding the vial upright ("something in front of the robot stops it short of the plate").
  - An A* route around the mapped vials was tried and dropped. After a few turns the keep-out's uncertainty about vials out of view grew to 20–30°, so either no route was found or the turns were refused. It also broke the open-desk case.
  - **Vial touch found and fixed.** In one of seven grid-to-plate runs the robot pushed vial 8 by 17 cm; it stayed upright.
    - **Cause.** The keep-out ignores mapped vials behind the plate's front edge, because the plate's support rods look like vials and the chassis can't get under the plate. That edge came from the dark-outline finder, and some frames fooled it into an edge 30 cm or even 11 cm ahead (true: 85 / 62 cm). Two things did it: a line through the bottoms of black vial caps on the desk, and a dark desk's shading. Every estimate replaced the last one, so a single bad frame switched off the guard for every vial beyond it. Which frames came in decided the outcome, so it was intermittent.
    - **Fix.** The keep-out's plate zone is now set only from two or more green front-row dots in view, which caps and shading can't fake. Dots are visible within about 50 cm, before the rods are close enough to matter. The dark-outline edge still guides the drive toward a far plate, but it can no longer switch off vial protection. The edge finder also ignores dark areas narrower than a quarter of the picture (vial caps), and needs its line to cover 40 % of its own span.
    - **Tests.** Two regression tests in `tests/test_click_target.py`. In Webots, four runs drove straight at the grid and the keep-out stopped each one before it, with no vial event. Open-desk placing still works.
- **Arm test updated.** `tools/sim/webots_arm_test.py` still placed with the old IK hover at 5 cm in, entered straight from the sideways carry pose, and tipped the vial about 10° while releasing it. It now uses the same upright descent as `do_place`: the base turns at carry height, then one upright move to the vertical reach. `scripts/dev/webots_check.sh`: 6/6 OK, placed 6.7 cm in, tilt 0.1°.

### Round the vials to the plate, and one-bottle auto start (D46, 2026-12-22)

- **Destination.** Two ways to choose it, both real destinations now: click the plate in the camera view, or click a front-row spot (nodes 700–714) on the workbench map. Other map nodes are refused with a reason: the arm cannot reach them. If the robot cannot stand in front of the chosen spot, it takes the nearest one it can and says so. Vials hidden behind others are not seen at first, so the spot can still change on the way.
- **The way there** (`main/autonomy/desk_route.py`). Never between the vials (gaps 25 cm, robot 21.4 cm wide): back out, drive sideways in front of the vials, then straight up a free lane. **While all 12 vials stand on the desk only the four end spots 700, 701, 713 and 714 can be reached.**
- **Auto start = one bottle** (`mission.bottles_per_run`, default 1). The robot chooses a front vial with a free way from the map, picks it, takes it round the others and finishes with COMPLETE. It no longer turns in circles to search, looks round at most once if it sees nothing, and does not pick at all when no plate spot is left. An unread number does not stop it ("number not read").
- **Start with bottle numbers given** used the older search here; it uses the same routine since D47, below.
- **Knowing where it is.** The pose is corrected in every settled frame from the plate's front-row dots, or from the mapped vials plus the plate's front edge. While holding a vial, turns came out about 7 % shorter in Webots (`drive.turn_carry_gain` 0.93, set in `main/hardware/webots.py`).
- **Vial positions.** The detector's boxes end above the vial's base, which put vials 2.3 cm too far away (median of 189 sightings). `vial_keepout.box_bottom_frac` (0.05 in Webots, 0 = off on the real robot) brings that to 0.4 cm.
- **Stopped in the lane.** The robot backs out and looks again, twice at most, then pauses holding the vial.
- **Vial safety: two events while this was built.**
  - **One touch** (vial 3, not moved) while the old search chased half-read labels close to the vials. The exact cause was not proven; that search is no longer used by auto start.
  - **Two vials pushed** (7 and 11). A mistake in the test setup made every vial-map update crash, and the robot drove on with an empty map. The crash was in the test setup, but the project counted a frame as "map is fresh" before processing it. Now a frame counts only once it is on the map; otherwise the robot refuses to drive by itself and says why. Repeated with the same fault: it did not move.
- **Results (Webots, final version).** 12 of 12 missions finished (2 clicked, 10 auto start; three simulators, four in a row each), no vial event, vials upright on the plate (tilt ≤ 0.3°). `scripts/dev/webots_check.sh`: 6/6 OK.
- **Known limits.** The detector takes floor tiles beside the desk for objects. They are kept on the map when they could be a vial at the very edge, so the robot may stop for one.
- **To measure on the real robot before using this:**
  - The start position: `mission.desk.start_x_cm` and `start_to_row_cm`. The robot must start there, facing the plate.
  - `drive.turn_carry_gain`, the turn rate, and `box_bottom_frac`.
  - The plate's colour limits and the camera height, for the dots and the plate edge.

### Start with bottle numbers uses the same routine (D47, 2026-12-22)

- **What it does.** The robot stands in front of one reachable vial after the other, reads its label, and picks it only when the number is confirmed and wanted. It then carries it round the vials as in D46 and goes on with the next number. Unlike plain auto start it does not stop after one bottle.
- **How a number is confirmed** (`main/vision/label_book.py`). The detector often draws one box round vials standing behind each other and then never reads the front one. So the front vial is cut out of the picture at its place on the map. The number counts only if:
  - the robot faces the vial (within 7–8°). Turned 13–25° away, an 8 was read as 1;
  - it shows from two distances. The robot steps nearer, up to four views (47 to 36.5 cm);
  - it has a clear majority of the readings.
- **When it cannot be fetched**, the run ends with FAILED and says why: not found (with the numbers it did read), other bottles in the way, label not readable, or the pick failed twice. What was placed before that is listed. Vials behind others stay out of reach until the front one is gone. If the gripper already holds another bottle, a start with numbers is refused.
- **Number 12 could not be read at all before.** Labels are checked against the spot numbers of the workbench map, which has no spot 12, so 12 was refused and sometimes came out as 1. `vision.extra_vial_numbers` (default `[12]`) adds vial numbers that are no spot. **Add any other real vial number that is not a spot (13–20, for example).**
- **Hidden vials are mapped too near.** The foot of a vial in the next row is hidden by the cap in front, which put it 9 cm behind instead of 25, and the front vial was passed over as shut in. The planner now ignores what stands straight behind (7 cm or more). The keep-out is unchanged and still checks every drive against it.
- **Results (Webots).** Final version: 4 of 4 starts with numbers fetched exactly the bottles asked for (7 bottles, among them 8, 9, 10 and 12), a vial behind another (6) was refused with the reason, and one plain auto start finished. No vial event, vials upright (tilt ≤ 0.2°). Label measurements: 0 of 40 vials confirmed wrong at positions like those the robot reads from (9 stayed unread, measured with three views and before the fix for 12).
- **Known limits.** A run for one number takes about 1.5 to 2.5 minutes, because the robot may have to read all four front vials first. Labels were measured only in Webots; repeat it with the real camera and labels before relying on it.

### Back to the start after placing (D48, 2026-12-22)

- **What it does.** After a vial is on the plate, the robot drives back to where it stood when the mission started, facing the same way. This holds for auto start, starts with bottle numbers (once, after the last one) and clicked tasks. It backs out of the lane, drives sideways in front of the vials and turns; never between them (`route_back` in `main/autonomy/desk_route.py`). The mission shows RETURN_HOME on the way and COMPLETE only when it is back. `mission.return_home_at_end` (default `true`) switches it off.
- **It stays where it is** when nothing was put on the plate, when a vial is still in the gripper, or when a clicked object was only put down on the desk.
- **If the way back is blocked**, the mission still ends as it would have, with the reason and a warning; the vial is delivered. A start very close to a vial is approached only as far as the free strip in front of the vials.
- **A new clicked task during the drive back** starts at once and later returns to the first start position. STOP ends the drive where the robot is.
- **World reset in Webots.** The robot now waits at its start, so a reset no longer showed in its position and it still took the plate's spots for full. The app now also checks whether the vials it placed are still there. **On the real robot it cannot know that you emptied the plate: restart the app after emptying it.**
- **Results (Webots, final version).** 7 of 7 missions (3 auto, 2 clicked, 1 with numbers, 1 auto from a turned start) ended within 2.5 cm and 3° of the start, no vial event. The drive back takes about 25 s.

## Updating after lab measurements

Change the parameters in the Fusion "Workbench" or "robot" file, then:
1. Re-export `data/sim/workbench_geometry.json` (Fusion script) and/or the robot: run `tools/sim/fusion_export_robot.py` in Fusion, then `.venv/bin/python tools/sim/import_fusion_robot.py`. A changed user parameter or arm joint still needs its value updated in `robot_geometry.json`.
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
