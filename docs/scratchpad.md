# FEF-AI 4SD Robot — System Review & Upgrade Scratchpad

> **Purpose:** Engineering scratchpad for upgrading the `robot-arm` chemical test-bottle sorting robot on `dev`.
> **Target Compute:** Raspberry Pi 4 (CPU-only deployment) — see [`docs/vision_model_plan.md`](vision_model_plan.md) for the complete dataset, NCNN detector, printed 1–3 digit OCR, 2-camera, and live `workbench-format.png` overlay plan.
> **Baseline:** `59 passed` (`pytest -q tests`), Arduino firmware `fef4sd-robot 1.1`, Python package `main/` (25 modules).

---

## 1. System & Hardware Audit Baseline

### 1.1 Physical Hardware Observations
From inspection of the real hardware build and `data/dataset_real/`:

| Area | Observed State | Risk / Impact |
|---|---|---|
| **PCA9685 Servo Power** | PCA9685 green `V+` screw terminal is **empty/unwired**; board hangs on 4 jumper wires to Pi 5 GPIO | 4× `MG996R` servos draw `1.5–2.5 A` stall each (`6–10 A` peak). Powering from Pi 5V causes brownouts, Pi reboots, or GPIO damage; loose PCB risks I2C disconnects |
| **Drive Motors (Asymmetric)** | Front 2 wheels use **yellow plastic TT geared motors**; rear 2 wheels use **cylindrical metal-geared DC motors** (`25GA-370` class) | Front/rear RPM and torque mismatch causes wheel scrub, curved straight driving, and inaccurate dead reckoning (`Navigator`) |
| **Battery & Shield Losses** | 2S 18650 pack (`2× 3.7 V 2600 mAh`) wired to HW-130 `EXT_PWR`; L293D drops ~`1.5–2 V` | Effective motor voltage is ~`5.4–6.4 V`; `A2` battery divider status is unverified (floating `A2` can falsely trigger `min_battery_pct` `8%` lockouts) |
| **Gripper Jaws vs. Glass Vials** | Bare metal parallel-jaw claw picking **clear glass test vials** (~`6 cm` tall, no cap, paper tape label) | Hard metal on smooth glass slips easily or risks cracking vials without compliant silicone/rubber padding |
| **Camera Mounting** | USB webcam is loose/unmounted | Any bump invalidates `PixelToWorld` homography (`data/ik_homography.json`) and pixel-to-bearing/range geometry |
| **Pi GPIO RGB LED** | `config.json` enables GPIO pins `7, 8, 25`, while only I2C wires are connected on the Pi header; chassis has direct-wired front/rear LEDs | Harmless if `gpiozero` succeeds silently, but pins don't reflect the physical chassis LEDs |

### 1.2 Codebase Audit Findings

| # | Location | Finding |
|---|---|---|
| 1 | `main/ik.py`, `main/controller.py`, `main/mission.py` | **`ArmIK` and `PixelToWorld` are orphaned:** only `tools/ik_pick.py` and `tools/calibrate_ik.py` use `ArmIK`; `RobotController.do_pick()` / `do_place()` and `Mission` still use fixed open-loop `poses` (`pick_reach`, `place_reach`). |
| 2 | `config.json:89-106` | **Pose calibration mismatch:** `pick_reach` uses shoulder `175°` while `place_reach` still uses shoulder `62°` (likely left over before shoulder direction/limits were changed). |
| 3 | `main/arm.py:39-67` | **Boot snap & unsynchronized motion:** `ArmController.start()` writes all 4 channels at once (current spike + sudden snap if physical arm wasn't at `home`); `move_to()` steps each joint by a fixed `step_deg` (`2°`) instead of proportional joint interpolation, so joints finish at different times. |
| 4 | `arduino/fef4sd_robot/fef4sd_robot.ino` | **No trim, no ramp, slow sonar:** No per-motor PWM trim for mixed front/rear motors; instant PWM step (`runMotor`) can jerk/spill liquid in vials; `DIST_PERIOD_MS = 60` (`180 ms` 3-sample median latency) is slow during final approach. |
| 5 | `main/serial_link.py:40, 56-59, 105-108` | **Thread safety & reconnect gaps:** `status()` reads `self._status` without `self._cond`; `_reader()`/`_poller()` sleep on serial exceptions without reconnecting if USB resets/brownouts occur. |
| 6 | `main/controller.py:44-80`, `config.json:152-157` | **No `battery.enabled` toggle:** If Arduino `A2` is unwired/floating, spurious low ADC values can latch `low_battery` and block all drives/missions. |
| 7 | `main/vision.py:409, 427, 396-398` | **Redundant init work:** `self.f_px` is computed twice in `VisionSystem.__init__`; legacy `DigitReader` (`output/models/digit_knn.npz`) and `ClassicalDetector` are loaded even when `vision.detector == "handwritten"`. |
| 8 | `main/handwritten.py:117-222` | **Single-digit & range fragility:** `HandDigitReader` only recognizes single digits (`1–9`, with `6`/`9` merged as `'69'`); range estimate uses handwritten digit pixel height (`bottle_digit_cm = 0.9`), which varies widely by pen thickness and viewing angle. |
| 9 | `main/mission.py` (1,154 lines) | **Monolith:** Autonomous sorting, click-to-target (`_c_*`), A* obstacle detouring, and recovery logic are all in one large class. |
| 10 | `main/webapp.py:214` | **MJPEG stream hang on exit:** `/video.mjpg` generator uses `while True:` with no check on `robot.feed.running`, which can stall `WebServer.stop()` if a browser client stays connected. |
| 11 | `main/voice.py`, `main/local_llm.py`, `scripts/fef4sd-robot.service` | **Dead/overlapping code & stale path:** `VoiceListener` in `main/voice.py` is superseded by `main/speech.py`; `LocalReasoner` overlaps with `AIPlanner`; `scripts/fef4sd-robot.service` still references `/home/pi/FEF4SD_Robot`. |

---

## 2. Phase 0 (P0) — Hardware & Electrical Readiness (Before Floor Runs)

> Complete these physical checks before running autonomous missions with the arm and wheels on the floor.

- [ ] **Dedicated Servo Power (`PCA9685 V+`):**
  - Add a **5 V–6 V, ≥ 5 A (8 A peak recommended) UBEC / DC-DC buck converter** fed from the main battery switch.
  - Wire buck output `+` / `−` to the PCA9685 green `V+` / `GND` screw terminal, add a **470–1000 µF electrolytic capacitor** across the servo rail, and verify **common GND** between battery, UBEC, PCA9685, Arduino, and Pi.
  - Confirm Pi I2C jumper wires only carry `3.3 V VCC`, `GND`, `SDA`, `SCL` (no servo current through Pi).
- [ ] **Mechanical Mounting:**
  - Secure the PCA9685 board on standoffs/Velcro away from metal chassis edges.
  - Rigidly mount the USB webcam on a fixed bracket overlooking the front pick zone so `PixelToWorld` homography stays valid.
- [ ] **Vial-Safe Gripper Padding:**
  - Line the inside of the metal gripper jaws with **silicone sheet / neoprene / heat-shrink grip pads** for secure, non-slip, crack-free gripping of small glass vials.
- [ ] **Drive Train & Power Alignment:**
  - Decide whether to keep mixed TT + 25GA-370 motors (compensated via Phase 1 firmware `TRIM`) or standardize all 4 wheels to matching metal-geared motors (strongly recommended for straight tracking & A* dead reckoning).
  - Verify HW-130 motor power wiring and measure real battery voltage under load; wire the `20 kΩ / 10 kΩ` divider to Arduino `A2` (or disable battery lockout in Phase 1 if not wired yet).
- [ ] **Config & GPIO Check:**
  - Confirm `i2cdetect -y 1` sees `0x40` cleanly with servos plugged in.
  - Align `config.json` -> `"rgb"` (`"backend": "none"` if no Pi GPIO RGB LED is attached).

---

## 3. Phase 1 (P1) — Firmware v1.2 & Drive Precision

**Target files:** `arduino/fef4sd_robot/fef4sd_robot.ino`, `main/serial_link.py`, `main/controller.py`, `main/settings.py`, `config.json`

- [ ] **Per-motor PWM trim (`TRIM` command):**
  - Add `TRIM <t1> <t2> <t3> <t4>` (e.g. `0.50..1.20` scale or `%`) in `fef4sd_robot.ino` and `ArduinoLink.set_motor_trim()` so faster yellow TT front motors can be matched to slower rear metal-geared motors without rewiring.
- [ ] **Soft-start / soft-stop PWM ramping (anti-spill):**
  - Ramp PWM up/down over ~`80–120 ms` in `loop()` for `DRV` commands (while keeping `STOP` / `ESTOP` / `OBSTACLE` instantaneous), preventing sudden jerks that tip or spill chemical test bottles.
- [ ] **Faster obstacle sampling:**
  - Reduce `DIST_PERIOD_MS` from `60 ms` to `30 ms` (3-sample median latency drops from ~`180 ms` to ~`90 ms`), and verify no echo crosstalk at close range (`5–15 cm`).
- [ ] **Battery sense toggle & smoothing:**
  - Add `"enabled": true/false` under `config.json` -> `"battery"` (and `DEFAULTS` in `main/settings.py`) plus a multi-sample moving average in `RobotController._battery()`, preventing floating-`A2` false lockouts during bench testing.
- [ ] **`ArduinoLink` thread safety & USB auto-reconnect:**
  - Protect `_status` reads/writes with `self._cond` in `main/serial_link.py`.
  - Add exponential-backoff serial reconnect in `_reader()`/`_poller()` and re-send `MAP`, `TRIM`, and `LIM` upon seeing a firmware `BOOT` event.

**Verify P1:**
```bash
python tools/wiring_test.py
# Bench obstacle test: hand at 8 cm blocks DRV forward within <120 ms
# Straightness test: 100 cm forward drive stays within <5 cm lateral drift
```

---

## 4. Phase 2 (P2) — Closed-Loop IK Arm Control & Safe Vial Manipulation

**Target files:** `main/arm.py`, `main/ik.py`, `main/controller.py`, `main/mission.py`, `config.json`, `tools/calibrate_arm.py`, `tools/calibrate_ik.py`

- [ ] **Measure real 4-DOF arm geometry & fix poses:**
  - Measure exact `base_height_cm`, `shoulder_fwd_cm`, `upper_arm_cm`, `forearm_cm`, and servo zero-offsets (`base`, `shoulder`, `elbow`) on the physical arm.
  - Re-calibrate all 6 poses (`home`, `carry`, `pick_ready`, `pick_reach`, `place_ready`, `place_reach`) with `tools/calibrate_arm.py` so `place_reach` matches the real arm orientation (fixing the current `62°` vs `175°` mismatch).
- [ ] **Synchronized proportional interpolation & safe boot (`main/arm.py`):**
  - Update `ArmController.move_to()` so all joints scale step sizes proportionally to `max(|goal - cur|)` and reach the target pose simultaneously along a smooth linear joint trajectory.
  - Stagger channel energization on `start()` (or ramp gently) to avoid power-on current spikes and sudden arm snaps.
- [ ] **Wire `ArmIK` + `PixelToWorld` into `RobotController` & `Mission`:**
  - Add `pick_at(x, y, z)` / `place_at(x, y, z)` (or target pixel `(px, py)` → `PixelToWorld.map()` → `ArmIK.inverse()`) with hover (`+approach_dz_cm`) → descend → gentle grip → lift → carry, falling back to calibrated named poses if uncalibrated or out of reach.
  - Use base yaw rotation from `ArmIK` for final `±5°` lateral alignment instead of twisting the entire 4WD skid-steer chassis on the floor.
- [ ] **Two-stage gentle vial grip & grasp verification:**
  - Close gripper to `gripper_closed` in small steps with settle time (`0.4–0.6 s`) suited for glass vials.
  - *(Optional hardware)* Add a micro limit switch or FSR pad on one jaw (wired to an Arduino analog/digital pin or Pi GPIO) for deterministic grasp confirmation in `PICK` and `VERIFY`.

**Verify P2:**
```bash
python tools/calibrate_arm.py
python tools/calibrate_ik.py --check 0 20 3
python tools/ik_pick.py --dry-run
.venv/bin/python -m pytest -q tests/test_ik.py tests/test_robot.py
```

---

## 5. Phase 3 (P3) — Vision & Designated-Spot Reliability

> **Detailed Vision & Workbench Plan:** See [`docs/vision_model_plan.md`](vision_model_plan.md) for the full Raspberry Pi 4 implementation blueprint (`YOLO11n`/`YOLO26n` NCNN `vial` + `ood`, printed 1–3 digit CNN reader, `workbench-format.png` homography overlay across all 124 spots, and 1→2 camera switching).

**Target files:** `main/vision.py`, `main/handwritten.py`, `main/targeting.py`, `tools/make_yolo_dataset.py`, `tools/train_yolo.py`, `tools/train_handwritten.py`

- [ ] **Homography-based range & bearing for bottles and spots:**
  - When `PixelToWorld` is calibrated, compute bottle/spot `(x, y)` on the floor from the bottom-center pixel of the bottle / spot box instead of relying solely on handwritten digit pixel height (`bottle_digit_cm = 0.9`), which varies with handwriting size.
- [ ] **Train YOLOv8n (exported to NCNN) on real webcam images:**
  - Record real test-vial and spot images from the mounted robot webcam via `tools/make_yolo_dataset.py --record` under actual lab lighting.
  - Train with `tools/train_yolo.py`, export to NCNN for Raspberry Pi 5 speed, and enable `vision.detector = "yolo"` for clean crops at `40–120 cm` range.
- [ ] **Multi-digit / unambiguous designated-spot markers:**
  - Expand `HandDigitReader` or pair multi-digit connected components horizontally (like `digits.py`) if sorting beyond `1–9` (note: `README` / `config.json` support up to `20`, while `HandDigitReader` is currently single-digit `0..9` with `6`/`9` merged).
  - Consider printed **AprilTag / ArUco** or color-coded spot cards (`vision.slot_card_hsv`) for designated spots so `6` vs `9` and specular glass glare never misroute a chemical bottle.
- [ ] **Vision init & performance cleanup (`main/vision.py`):**
  - Remove the duplicate `self.f_px` computation (`lines 409, 427`).
  - Lazy-load `DigitReader` / `ClassicalDetector` only when `hand` detector is not active, saving startup memory/time on Pi 5.

**Verify P3:**
```bash
python tools/train_handwritten.py --evaluate
.venv/bin/python -m pytest -q tests/test_master_spec.py tests/test_click_target.py
```

---

## 6. Phase 4 (P4) — Architecture Refactoring, Navigation & Dashboard Polish

**Target files:** `main/mission.py`, `main/navigation.py`, `main/webapp.py`, `main/voice.py`, `main/local_llm.py`, `scripts/fef4sd-robot.service`

- [ ] **Split `main/mission.py` (1,154 lines):**
  - Extract autonomous sorting (`AutoMission`), click-to-target (`ClickMission`), and A* waypoint follower (`PathFollower`) into focused modules or mixins while preserving the `Mission` facade API used by `RobotController` and tests.
- [ ] **Clean up dead/overlapping code & deployment unit:**
  - Remove legacy `VoiceListener` from `main/voice.py` (keep `ConsoleInput` or move it into `speech.py`).
  - Merge or remove unused `LocalReasoner.explain()` in `main/local_llm.py` alongside `AIPlanner`.
  - Fix `/video.mjpg` generator loop in `main/webapp.py:214` to exit cleanly when `not robot.feed.running`.
  - Update `scripts/fef4sd-robot.service` `WorkingDirectory` and `ExecStart` to match the real repo path (`/home/pi/robot-arm`).
- [ ] **Dashboard calibration & diagnostics panel:**
  - Surface live `Navigator` drift, `PixelToWorld` calibration status, motor trim values, and a one-click `"Test Arm Pose"` / `"Run Wiring Check"` safety panel in `main/static/index.html`.
- [ ] **Navigation & glass-sensing upgrades (hardware):**
  - Add wheel encoders (optical slots on the motor shafts) for drift-free `Navigator` odometry.
  - Add a **VL53L0X / VL53L1X I2C ToF** sensor (or angled side ultrasonics) — ultrasonic echoes off small cylindrical glass vials at oblique angles can be weak, whereas optical ToF + camera homography closes the final `5–25 cm` blind spot reliably.

---

## 7. Recommended Execution Order & Bench-to-Floor Runbook

1. **Hardware first (P0):** Wire dedicated 5–6 V UBEC + capacitor to PCA9685 `V+`, mount PCA9685 & USB webcam rigidly, pad gripper jaws.
2. **Firmware + Link (P1):** Flash updated `fef4sd_robot.ino`, run `tools/wiring_test.py`, tune `TRIM` and `drive.forward_cm_per_s` / `turn_deg_per_s`.
3. **Arm + IK (P2):** Run `tools/calibrate_arm.py` and `tools/calibrate_ik.py`, verify with `--check`, then integrate `ArmIK` into `RobotController`.
4. **Vision + Mission (P3–P4):** Capture real vial/spot dataset, retrain `hand_digits.npz` / YOLOv8n, refactor `mission.py`, and run full test suite + `--simulate` + supervised floor trial (1 vial → 3 vials → obstacle detour).

```bash
# Always verify after every phase:
.venv/bin/python -m pytest -q tests
python run.py --simulate --autostart --bottles 3 --seed 1
```

---

## 8. Living Measurements & Decision Log

Fill in measured values from your physical robot here as you calibrate:

| Parameter | Current Default (`config.json`) | Measured / Final Value | Verified Date |
|---|---|---|---|
| `motors.map` | `["L-", "L-", "R-", "R-"]` | | |
| Motor trim (`M1..M4`) | `1.0, 1.0, 1.0, 1.0` | | |
| `drive.forward_cm_per_s` | `14.0` | | |
| `drive.turn_deg_per_s` | `85.0` | | |
| `arm.ik.base_height_cm` | `12.0` | | |
| `arm.ik.shoulder_fwd_cm` | `3.0` | | |
| `arm.ik.upper_arm_cm` | `10.5` | | |
| `arm.ik.forearm_cm` | `15.0` | | |
| `arm.gripper_open` / `gripper_closed` | `35` / `100` | | |
| `arm.poses.pick_reach` | `[90, 175, 70, 35]` | | |
| `arm.poses.place_reach` | `[90, 62, 72, 100]` | | |
| `vision.bottle_digit_cm` / `slot_digit_cm` | `0.9` / `4.0` | | |
| `battery.divider_ratio` / `A2` wired? | `3.0` (unverified) | | |
