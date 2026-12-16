# FEF-AI 4SD Chemical Test-Bottle Sorting Robot — Architecture

> **Scope:** Autonomous mobile manipulator designed to locate small numbered glass chemical test bottles (handwritten labels) and place each bottle on its matching numbered spot.
>
> For historical v4 notes, see [`docs/CHANGES.md`](CHANGES.md) (note: earlier entries refer to `main/` by its former package name `fef4sd/`). For the active hardware & software upgrade plan, see [`docs/scratchpad.md`](scratchpad.md).

---

## 1. Physical Hardware Architecture

| Subsystem | Observed Component / Interface | Details & Notes |
|---|---|---|
| **Main Compute** | Raspberry Pi 5 (64-bit OS, Python ≥ 3.11) | Active cooler case; runs vision, tracking, navigation, mission state machine, safety validator, Flask web UI, voice/LLM |
| **Low-Level MCU** | Arduino UNO + **HW-130 V0.0.4** (L293D shield) | Connected to Pi via USB serial (`/dev/ttyACM0`, `115200` baud). Shield uses `D3–D8, D11, D12` (`AFMotor.h`) |
| **Drive Motors** | 4WD differential chassis (`M1`–`M4`) | **Asymmetric mix:** front 2 wheels are yellow plastic TT geared motors; rear 2 wheels are cylindrical metal-geared DC motors (`25GA-370` class). Mapped via `config.json` -> `motors.map` |
| **Ultrasonic** | HC-SR04 on front bumper | `TRIG` → `A0`, `ECHO` → `A1`; sampled every `60 ms` with a 3-sample median filter (~`180 ms` full window) |
| **Robot Arm** | 4-DOF metal-bracket arm (`MG996R` servos) | Base yaw (under turntable plate), shoulder pitch, elbow pitch, parallel-jaw metal gripper |
| **Servo Driver** | PCA9685 16-channel 12-bit PWM (`0x40`) | Pi I2C bus `1` (`SDA`/`SCL`, `50 Hz`, `500–2500 µs`); channels `0–3` = `base, shoulder, elbow, gripper` |
| **Power** | 2S 18650 pack (`2× 3.7 V 2600 mAh` = `7.4 V` nom) | Wired to shield `EXT_PWR`; battery voltage sense on `A2` (`20 kΩ / 10 kΩ`, ratio `3.0`). **PCA9685 `V+` requires a dedicated `5–6 V ≥5 A` UBEC/buck supply with common GND (never Pi 5V).** |
| **Camera & Audio** | USB webcam (+ optional USB mic / speaker) | `640×480` MJPG (`hfov_deg = 60.0` default); webcam must be rigidly mounted for calibrated floor homography |
| **Status LED** | Configured Pi GPIO RGB (`7, 8, 25`) | `gpiozero.RGBLED`; chassis also has front/rear indicator LEDs |

---

## 2. System Data Flow & Control Layers

**Core safety invariant:** *Nothing moves hardware unless `SafetyGuard.validate()` approves it, and only `RobotController` talks to the Arduino link and arm controller.*

```text
                       ┌────────────────────── Raspberry Pi 5 (Python ≥3.11) ───────────────────────┐
 USB Camera (MJPG) ──► │ VisionWorker ──► Handwritten/Ink or YOLOv8n ──► ByteTrack ──► HandDigitReader│
                       │      │                                                                      │
                       │      ├──► ObjectRegistry (memory + SQLite `objects`)                        │
                       │      ├──► ClickTargeting (ByteTrack / GrabCut+CSRT + PixelToWorld)          │
                       │      └──► obs ──► Mission (14 states + 6 click states) & FailureMonitor     │
                       │                        │                                                    │
 Mic (Whisper/Vosk) ─► │ commands.py            ▼                                                    │
 Web UI (Flask) ─────► │   parse_command ─► SafetyGuard ◄── AIPlanner (Ollama / rule_plan, `ai` cap) │
                       │                        │                                                    │
                       │                        ▼                                                    │
 Speaker (Piper/espeak)│               RobotController ◄──► Navigator (pose, 5cm grid, A*)           │
                       └──────────────────┬──────────────┬───────────────────────────────────────────┘
                                          │ I2C (0x40)   │ USB Serial (115200 baud)
                                          ▼              ▼
                                      PCA9685         Arduino UNO + HW-130 (L293D)
                                  ch0..3 (MG996R)     M1..M4, HC-SR04 (A0/A1), Batt (A2)
                                                      [60 ms sonar, 5 cm floor, 3 s watchdog, E-stop]
```

---

## 3. Codebase Structure (52 files)

| Path | Role | Key Symbols / Responsibility |
|---|---|---|
| [`run.py`](../run.py) | CLI entry point | Parses `--simulate`, `--autostart`, `--port`, `--token`, `--camera`, `--console`, `--display`; configures rotating log `data/logs/robot.log` |
| [`config.json`](../config.json) | Runtime configuration | Merged over `DEFAULTS` in `main/settings.py`; speeds, motor map, safety limits, PCA9685, arm poses/IK, vision, mission, monitor, nav, web, voice, LLM |
| [`pyproject.toml`](../pyproject.toml) / [`requirements.txt`](../requirements.txt) | Packaging & dependencies | Python `>=3.11`, `uv` lockfile (`uv.lock`), optional groups `pi`, `voice`, `yolo`, `dev` |
| [`arduino/fef4sd_robot/fef4sd_robot.ino`](../arduino/fef4sd_robot/fef4sd_robot.ino) | Arduino UNO firmware `v1.1` | `AFMotor` drive, `MAP` per-motor wiring, `MOT` raw motor test, `LIM` obstacle floor (`5 cm`), `3 s` watchdog, latched `ESTOP` |

### `main/` Package (25 modules + 2 UI files)

| Layer | Module | Purpose & Key Symbols |
|---|---|---|
| **Orchestration** | [`main/app.py`](../main/app.py) | `Robot` class: wires hardware or `SimWorld`, starts `VisionWorker`, `Navigator`, `ObjectRegistry`, `ClickTargeting`, `Mission`, `AIPlanner`, `SpeechListener`, `Speaker` |
| **Settings** | [`main/settings.py`](../main/settings.py) | `DEFAULTS`, `load_config()`, `validate()`, `resolve()` |
| **Control & Safety** | [`main/safety.py`](../main/safety.py) | `SafetyGuard.validate()` (`Verdict`): enforces mode, source (`ai` restricted to `AI_ALLOWED`), E-stop latch, battery floor, comms health, speed/pulse/angle clamping |
| | [`main/controller.py`](../main/controller.py) | `RobotController`: single hardware gateway; 5 Hz `_sensor_loop()`, split long drives into `max_pulse_ms` chunks, dead-reckoned `heading_deg` + `Navigator` updates, `do_pick()` / `do_place()` / `scan()`, `radar` |
| | [`main/serial_link.py`](../main/serial_link.py) | `ArduinoLink`: background `_reader` / `_poller` (`STATUS?` every `0.2 s`), `send()`, `drive()`, `set_motor_map()`, `test_motor()`, `estop()`, `clear_estop()` |
| | [`main/pca9685.py`](../main/pca9685.py) | `PCA9685` (`smbus2` I2C PWM driver) & `NullPCA9685` stub |
| | [`main/arm.py`](../main/arm.py) | `ArmController`: `JOINTS` (`base, shoulder, elbow, gripper`), `move_to()`, `pose()`, `hold()`, `resume()` |
| | [`main/ik.py`](../main/ik.py) | `ArmIK` (analytic 4-DOF planar IK + yaw) & `PixelToWorld` (OpenCV floor homography). *Currently used by `tools/calibrate_ik.py` and `tools/ik_pick.py`; not yet wired into `RobotController`/`Mission`.* |
| | [`main/rgb_light.py`](../main/rgb_light.py) | `StatusLight`: `gpiozero.RGBLED` + background blinker for `estop` / `low_battery` |
| **Perception** | [`main/vision.py`](../main/vision.py) | `VisionSystem`, `VisionWorker`, `CameraSource` (MJPG `640×480` / video / `images:<folder>`), `ClassicalDetector`, `YoloDetector`, legacy `Tracker`, `annotate()` |
| | [`main/handwritten.py`](../main/handwritten.py) | `find_candidates()` (red ink = `slot`, dark pen on white paper = `bottle`), `HandDigitReader` (kNN on rotated 32×32 HOG glyphs, `6`/`9` merged as `'69'`), `TrackedHandwrittenDetector` (read-once + periodic audit), `YoloCandidates` |
| | [`main/bytetrack.py`](../main/bytetrack.py) | `ByteTracker`, `KalmanBox`, `Track`: Kalman + two-stage high/low IoU matching (centre-distance fallback off by default) |
| | [`main/digits.py`](../main/digits.py) | `DigitReader` (`16×24` bitmap kNN + Tesseract fallback) for `ClassicalDetector` / `YoloDetector` |
| | [`main/targeting.py`](../main/targeting.py) | `ClickTargeting`: `select()` (`bottle` by ByteTrack ID/number, generic object via `grabcut_box()` + `TrackerCSRT`, `slot` by track/number, `floor` via `PixelToWorld`), `_reacquire()` after turns |
| **Autonomy & Nav** | [`main/mission.py`](../main/mission.py) | `Mission`: 14-state autonomous loop (`_s_*`) + 6-state click-to-target (`_c_*`), A* obstacle detouring, slot inference (`marker_order`), VERIFY |
| | [`main/monitor.py`](../main/monitor.py) | `FailureMonitor`: detects 5 anomalies (`stuck`, `target_lost`, `wrong_number`, `platform_collision`, `missed_grasp`) and logs to SQLite `events` |
| | [`main/navigation.py`](../main/navigation.py) | `Navigator`: dead-reckoned `(x, y, heading)`, `5 cm` `120×120` (`6 m × 6 m`) occupancy grid with `18 cm` inflation, `plan()` (A* with soft escape margin & corner-cut guard), `steer()` |
| | [`main/registry.py`](../main/registry.py) | `ObjectRegistry`: tracks seen bottles & slots in memory + SQLite `objects` table with exponential position smoothing |
| | [`main/memory.py`](../main/memory.py) | `Memory`: thread-safe SQLite (`data/robot.db`) storing `runs`, `events`, `bottles` |
| **Commands, Voice & AI** | [`main/commands.py`](../main/commands.py) | `parse_command()` + `GRAMMAR_WORDS`: deterministic parser for drive, arm, gripper, mode, mission, status, E-stop |
| | [`main/speech.py`](../main/speech.py) | `SpeechListener` (faster-whisper → openai-whisper → Vosk + energy gate) and `Speaker` (Piper → espeak-ng → console) with rate-limited `EVENT_PHRASES` |
| | [`main/planner.py`](../main/planner.py) | `AIPlanner`: Ollama (`qwen2.5:1.5b`) JSON planner + `validate_plan()` (`MAX_STEPS = 4`, whitelist `HIGH_LEVEL_ACTIONS`) + `rule_plan()` fallback |
| | [`main/voice.py`](../main/voice.py) | `ConsoleInput` (used by `run.py --console`) and legacy `VoiceListener` (superseded by `speech.py`) |
| | [`main/local_llm.py`](../main/local_llm.py) | `LocalReasoner`: `interpret()` fallback for `Robot.handle_text()` when `parse_command()` returns `None` |
| **Web & Sim** | [`main/webapp.py`](../main/webapp.py) | `WebServer` / `create_app()`: token-authenticated (`X-Token` / `?t=`, rate-limited, CSP) Flask REST + MJPEG server |
| | [`main/static/index.html`](../main/static/index.html) / [`classic.html`](../main/static/classic.html) | Industrial dark UI (`FEF-AI4SD BOT CONTROL`) with camera click-to-target, floor map, joystick, servo sliders, pipeline, registry, voice & AI consoles |
| | [`main/sim.py`](../main/sim.py) | `SimWorld`, `SimLink`, `SimPCA`, `SimCamera`: 2D arena rendering bottle/slot sprites at accelerated `time_scale` |

### `tools/`, `tests/`, `scripts/`, `output/`, `data/`

* **Tools (`tools/`):** `wiring_test.py`, `calibrate_arm.py`, `calibrate_ik.py`, `ik_pick.py`, `train_handwritten.py`, `train_digit_model.py`, `make_yolo_dataset.py`, `train_yolo.py`, `generate_dataset.py`, `evaluate_detector.py`, `ros2_observer.py` (starter ROS 2 publisher).
* **Tests (`tests/`):** `test_robot.py`, `test_master_spec.py`, `test_monitor.py`, `test_click_target.py`, `test_ik.py` (**59 tests total**).
* **Scripts (`scripts/`):** `fef4sd-robot.service` (systemd unit), `start_tunnel.sh` (Cloudflare quick tunnel).
* **Models, Weights & Data (`output/`, `data/`):** `output/models/` (`hand_digits.npz`, `digit_knn.npz`, `printed_digits.npz`, gitignored), `output/weigths/` (Roboflow `weights.pt` & eval artifacts, gitignored), `data/workbench_map.json` (`123` drop nodes), `data/assets/bottle_source.jpg`, `data/dataset_real/` (27 real bottle photos `_n1`..`_n3` + 20 slot photos + `labels.csv`).

---

## 4. Mission State Machine & Safety Architecture

### Mission States (`main/mission.py`)

```text
IDLE ──► SEARCH ──(unread)──► DETECT ──(confirmed)──► TRACK ──► APPROACH ──► ALIGN ──► PICK
           ▲                                            ▲            │                   │
           │                                            └──(detour)──┘ (A* on obstacle)  ▼
        VERIFY ◄── DROP ◄── TRANSPORT (find slot → go to slot) ◄─────────────────────────┘
           │
           └──(all done / max sweeps)──► COMPLETE ──(optional)──► RETURN_HOME ──► IDLE
```

* **Click-to-target mode (`start_click()`):** runs `TRACK → APPROACH → ALIGN → PICK → TRANSPORT → DROP → COMPLETE` (`CLICK_STATES`).
* **Paused / Fault states:** `PAUSED` (resumable), `FAILED` (terminal).

### Multi-Layer Safety Matrix

| Hazard / Rule | Arduino Firmware (`fef4sd_robot.ino`) | Raspberry Pi (`safety.py`, `controller.py`, `monitor.py`) |
|---|---|---|
| **Obstacle ahead** | `DIST_PERIOD_MS = 60 ms`, 3-sample median; blocks/aborts forward `DRV` below `activeLimit()` (hard floor `5.0 cm`) | `SafetyGuard._drive()` refuses forward below `obstacle_stop_cm` (`10 cm`) or `approach_min_cm` (`5 cm`); `Speaker` says *"Obstacle detected"* |
| **Emergency Stop** | `ESTOP` stops motors immediately & latches until `CLEAR` | `SafetyGuard.trigger_estop()` latches; `ArmController.hold()` freezes servos in place (keeps holding bottle); cleared only via `web` or `cli` |
| **Comms Loss** | `COMM_TIMEOUT_MS = 3000 ms` watchdog halts active moves (`comm_timeout`) | `_sensor_loop()` checks `link_age_s < comms_watchdog_s` (`2.0 s`); stops link & pauses mission |
| **Runaway Move** | `MAX_MOVE_MS = 2000 ms` cap per `DRV` | `max_pulse_ms = 1500 ms` chunking; `nav_error_pulses = 4` pauses mission on repeated non-obstacle failures |
| **Low Battery** | Reads raw `BATT_PIN = A2` ADC | `_battery()` pauses mission & refuses motion below `min_battery_pct` (`8%`), except `arm_pose("home")` |
| **AI Restrictions** | — | `source="ai"` restricted to `AI_ALLOWED = {"mode", "mission", "status", "stop"}`; never drives, moves arm, scans, or clears E-stop |
| **Execution Anomalies** | — | `FailureMonitor`: stuck wheels (back off + turn / pause), lost target (re-acquire turn), wrong number conflict, platform collision back-off, missed grasp retry |

---

## 5. Web Dashboard & REST API (`main/webapp.py`)

All `/api/*` and `/video.mjpg` endpoints require `X-Token` header or `?t=<token>` (rate-limited at 10 failures / 60 s per IP).

| Method & Path | Purpose |
|---|---|
| `GET /`, `/classic`, `/healthz` | Serve industrial dashboard (`index.html`), legacy page (`classic.html`), health check |
| `GET /video.mjpg` | Annotated MJPEG camera stream (`stream_fps = 8`, JPEG quality `65`) |
| `GET /api/state` | Full JSON telemetry: controller snapshot, mission, vision, voice, registry, click, map, planner, config, history |
| `GET /api/logs` | Recent SQLite events (`?n=150`, max `500`) |
| `POST /api/mode` | Switch `auto` / `manual` |
| `POST /api/mission` | Mission ops: `start`, `pause`, `resume`, `reset`, `stop`, `return_home`, `click` |
| `POST /api/estop`, `/api/estop/clear` | Trigger or clear latched E-stop |
| `POST /api/manual`, `/api/joystick` | Deadman-guarded driving, poses, joint nudges, gripper, scan |
| `POST /api/servo`, `/api/pose` | Direct joint angle or named pose in `manual` mode |
| `POST /api/click` | Click-to-target (`stage: "pick"|"place"`, pixel `x, y`, or `clear`) |
| `POST /api/planner`, `/api/command` | AI planner console (`robot.plan`) and natural-language command box (`robot.handle_text`) |
| `POST /api/home/set` | Reset `Navigator` origin & occupancy grid at current pose (`manual` only) |

---

## 6. Deployment, Calibration & Verification

### Installation (`uv` or `venv`)
```bash
# On Raspberry Pi 5 (64-bit Bookworm)
sudo raspi-config nonint do_i2c 0
sudo apt update && sudo apt install -y python3-opencv python3-numpy python3-venv espeak-ng libportaudio2 i2c-tools
i2cdetect -y 1   # expect 0x40 (PCA9685)

python3 -m venv --system-site-packages .venv && . .venv/bin/activate
pip install -r requirements.txt
```
Or with `uv` (`pyproject.toml` + `uv.lock`): `uv sync --extra pi --dev`.

### Required Calibration Order (Before Autonomous Floor Runs)
1. **Motor wiring map:** `python tools/wiring_test.py` (wheels off the ground).
2. **Drive kinematics:** measure `drive.forward_cm_per_s` and `drive.turn_deg_per_s` on the floor.
3. **Arm poses & limits:** `python tools/calibrate_arm.py` (verify `home`, `carry`, `pick_ready`, `pick_reach`, `place_ready`, `place_reach`).
4. **Camera & IK calibration (if using floor clicks / IK):** `python tools/calibrate_ik.py` and `--check 0 20 3`.
5. **Handwritten digit training (with real webcam photos):** `python tools/train_handwritten.py --evaluate`.

### Verification
```bash
.venv/bin/python -m pytest -q tests          # 59 passed (unit + integration)
python run.py --simulate --autostart --bottles 3
```
