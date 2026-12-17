# FEF-AI 4SD Robot — System Review & Upgrade Scratchpad

> **Purpose:** Engineering scratchpad for upgrading the `robot-arm` chemical test-bottle sorting robot on `dev`.
> **Target Compute:** Raspberry Pi 5 (CPU-only deployment) — see [`docs/vision_model_plan.md`](vision_model_plan.md) and [`docs/DOCUMENTATION.md`](DOCUMENTATION.md).
> **Current Verification State:** `78 passed` (`./scripts/check.sh`), Arduino firmware `robot 2.0` (`arduino/robot/robot.ino` + Wokwi simulation), Python package `main/` (`30` files).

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
| 4 | `arduino/robot/robot.ino` | ~~No trim, no ramp, slow sonar~~ → **Resolved in `robot 2.0`** (`TRIM`, `10 ms` slew ramp, `30 ms` `PCINT9` sonar, EMA battery, `WDTO_2S`). |
| 5 | `main/serial_link.py` | ~~Thread safety & reconnect gaps~~ → **Resolved** (`self._cond`-guarded `status()`, `serial_for_url`, auto-reconnect, `BOOT` replay). |
| 6 | `main/controller.py`, `config.json` | ~~No `battery.enabled` toggle~~ → **Resolved** (`"battery": {"enabled": true}` added; bench toggle ready). |
| 7 | `main/vision.py:409, 427, 396-398` | **Redundant init work:** `self.f_px` is computed twice in `VisionSystem.__init__`; legacy `DigitReader` (`output/models/digit_knn.npz`) and `ClassicalDetector` are loaded even when `vision.detector == "handwritten"`. |
| 8 | `main/handwritten.py:117-222` | **Single-digit & range fragility:** `HandDigitReader` only recognizes single digits (`1–9`, with `6`/`9` merged as `'69'`); range estimate uses handwritten digit pixel height (`bottle_digit_cm = 0.9`), which varies widely by pen thickness and viewing angle. |
| 9 | `main/mission.py` (1,154 lines) | **Monolith:** Autonomous sorting, click-to-target (`_c_*`), A* obstacle detouring, and recovery logic are all in one large class. |
| 10 | `main/webapp.py` | ~~MJPEG stream hang on exit~~ → **Resolved** (`/video.mjpg` checks `robot.feed.running`, SSE `/api/events`, Tailwind v4 offline UI). |
| 11 | `main/voice.py`, `main/local_llm.py`, `scripts/fef4sd-robot.service` | **Service path resolved** (`/home/pi/robot-arm`); `VoiceListener` / `LocalReasoner` kept minimal for backwards compatibility. |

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

## 3. Phase 1 (P1) — Firmware `v2.0` & Drive Precision

**Target files:** `arduino/robot/robot.ino`, `main/serial_link.py`, `main/controller.py`, `main/settings.py`, `config.json`

- [x] **Per-motor PWM trim (`TRIM` command):** Added in `robot.ino` (`v2.0`), `ArduinoLink.set_motor_trim()`, and `config.json -> motors.trim`.
- [x] **Soft-start / soft-stop PWM ramping (anti-spill):** Added `10 ms` slew-rate ramp in `robot.ino` for `DRV` while keeping `STOP` / `ESTOP` / `OBSTACLE` instantaneous.
- [x] **Faster obstacle sampling:** Upgraded to non-blocking `PCINT9` (`A1`) capture at `DIST_PERIOD_MS = 30 ms` (`~90 ms` 3-sample median latency).
- [x] **Battery sense toggle & smoothing:** Added `battery.enabled` toggle + firmware 8-sample EMA `battAdcFiltered` on `A2`.
- [x] **`ArduinoLink` thread safety, `BOOT` resync & USB auto-reconnect:** Protected `_status` with `self._cond`, added `serial_for_url` (`RFC2217` + USB) reconnect, and automatic `MAP`/`TRIM`/`LIM` replay on `BOOT`.
- [ ] **Flash `robot.ino` (`v2.0`) to physical UNO & tune physical `TRIM` / `forward_cm_per_s` on the floor.**

**Verify P1:**
```bash
python tools/wiring_test.py
# Bench obstacle test: hand at 8 cm blocks DRV forward within <120 ms
# Straightness test: 100 cm forward drive stays within <5 cm lateral drift
```

---

## 4. Phase 2 (P2) — Closed-Loop IK Arm Control & Safe Vial Manipulation

**Target files:** `main/arm.py`, `main/ik.py`, `main/controller.py`, `main/mission.py`, `config.json`, `tools/calibrate_arm.py`, `tools/calibrate_ik.py`

- [x] **Synchronized proportional interpolation & safe boot (`main/arm.py`):** Proportional multi-joint trajectories implemented and verified.
- [x] **Wire `ArmIK` + `PixelToWorld` into `RobotController` & `Mission`:** Added `pick_at` / `place_at` with calibrated-pose fallback and cylinder-clearance planning.
- [ ] **Physical arm & gripper calibration:** Measure real link lengths, re-calibrate all 6 poses (`tools/calibrate_arm.py`), and run `tools/calibrate_ik.py` on the mounted camera.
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

> **Detailed Vision & Workbench Plan:** See [`docs/vision_model_plan.md`](vision_model_plan.md) for the full Raspberry Pi 5 implementation blueprint (`YOLO11n`/`YOLO26n` NCNN `vial` + `ood`, printed 1–3 digit CNN reader, `workbench-format.png` homography overlay across all 124 spots, and 1→2 camera switching).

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

- [x] **Pipeline & Dashboard Infrastructure Implemented:** Fixed `/video.mjpg` clean exit, added `SSE /api/events`, updated `scripts/fef4sd-robot.service` (`/home/pi/robot-arm`), rebuilt dashboard with offline Tailwind CSS v4 + Workbench Blueprint (`123` nodes) + `4`-point calibration, added scripts/Docker/Wokwi, and verified `YOLO26n` + 3-layer `DigitCNN` (`output/models/vial_detector.onnx`, `printed_digits.onnx`) on Apple M4 Pro (`78 passed`).
- [ ] **Split `main/mission.py` & optional hardware:** Extract `AutoMission` / `ClickMission` when convenient; optionally add wheel encoders and VL53L0X ToF sensor.

---

## 7. Recommended Execution Order & Bench-to-Floor Runbook

1. **Hardware first (P0):** Wire dedicated 5–6 V UBEC + capacitor to PCA9685 `V+`, mount PCA9685 & USB webcam rigidly, pad gripper jaws.
2. **Firmware + Link (P1):** Flash updated `robot.ino`, run `tools/wiring_test.py`, tune `TRIM` and `drive.forward_cm_per_s` / `turn_deg_per_s`.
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
