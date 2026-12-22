# FEF-AI 4SD Chemical Test-Bottle Sorting Robot — Architecture

> **Scope:** Autonomous mobile manipulator engineered to detect numbered glass chemical test vials (`Vial`), reject known and unseen out-of-distribution distractors (`DOD` / `ood`), localize the engraved 123-node workbench schematic (`data/workbench_map.json`), and transport each vial to its matching numbered slot (`1–11`, `21–31`, `105/109/206/208`, `100–714`).
>
> **Related Docs:** [`docs/DOCUMENTATION.md`](DOCUMENTATION.md) (operator runbooks, configuration & changelog) · [`output/results/README.md`](../output/results/README.md) (model benchmark & training archive) · [`arduino/info.md`](../arduino/info.md) (UNO firmware `v2.0` & wiring reference)

---

## 1. Physical Hardware & Runtime Compute

| Subsystem | Component / Interface | Details & Notes |
|---|---|---|
| **Main Compute** | **Raspberry Pi 5** (64-bit OS, Python ≥ 3.11) or Docker (`sim` / `pi`) | `OMP_NUM_THREADS=3`, `OPENBLAS_NUM_THREADS=3`, `cv2.setNumThreads(3)`; runs pure OpenCV `cv2.dnn` ONNX perception (zero PyTorch at runtime), ByteTrack, A* navigation, `SafetyGuard`, Flask SSE + REST dashboard, and voice/LLM |
| **Low-Level MCU** | **Arduino UNO** (`robot 2.0` — [`arduino/robot/robot.ino`](../arduino/robot/robot.ino)) + **HW-130 V0.0.4** (L293D shield) | USB serial (`/dev/ttyACM0` or `rfc2217://localhost:4000` for Wokwi, `115200` baud). Shield uses `D3–D8, D11, D12` (`AFMotor.h`) |
| **Drive Motors** | 4WD differential chassis (`M1`–`M4`) | Four TT gear motors (D19 in `docs/HARDWARE_BUILD.md`) calibrated at boot via `MAP` (`motors.map`) and balanced via `TRIM` (`motors.trim`, `0.50–1.25`) + `10 ms` PWM slew-rate ramp |
| **Ultrasonic** | **HC-SR04** on front bumper | `TRIG` → `A0`, `ECHO` → `A1` (`PCINT9` non-blocking interrupt capture every `30 ms`, `15 ms` timeout, ~`90 ms` 3-sample median window) |
| **Robot Arm** | 4-DOF metal-bracket arm (`MG996R` servos) | Base yaw turntable, shoulder pitch, elbow pitch, parallel-jaw gripper |
| **Servo Driver** | **PCA9685** 16-channel 12-bit PWM (`0x40`) | Pi I2C bus `1` (`50 Hz`, `500–2500 µs`); channels `0–3` = `base, shoulder, elbow, gripper`; synchronized proportional interpolation (`ArmController.move_to`) |
| **Power & Battery Sense** | 2S 18650 pack (`7.4 V` nom / `8.4 V` max) | Shield `EXT_PWR`; `A2` divider (`20 kΩ / 10 kΩ`, ratio `3.0`, 8-sample EMA in firmware, bypassable via `battery.enabled: false`). **PCA9685 `V+` requires a dedicated `5–6 V ≥ 5 A` UBEC + common GND.** |
| **Cameras (`CameraManager`)** | State-gated `front` (`640×480` MJPG) + optional `wrist` camera | Single active capture stream at a time. The mission keeps `front` active in every state (each AUTO drive pulse waits for fresh front-camera frames for the vial keep-out map); the grasp check switches to `wrist` only for the frames it needs (`App._grab_wrist`) |
| **Status LED & Virtual Bench** | Pi GPIO RGB (`gpiozero`) + **Wokwi Simulation** | [`arduino/robot/diagram.json`](../arduino/robot/diagram.json) models HW-130 `74HC595` + M1–M4 LEDs + `HC-SR04` + Battery Pot over `RFC2217` |

---

## 2. System Data Flow & Control Layers

![FEF-AI 4SD System Architecture](diagrams/system_architecture.png)

**Core control invariants:**
1. **Single safety choke point:** Every chassis move and arm action—whether issued by autonomous `Mission`, the Web UI, Voice commands, or the Advisory `AIPlanner`—must pass [`SafetyGuard.validate()`](../main/core/safety.py).
2. **Exclusive hardware ownership:** Only [`RobotController`](../main/autonomy/controller.py) calls [`ArduinoLink`](../main/hardware/serial_link.py) and [`ArmController`](../main/hardware/arm.py).
3. **Independent MCU safety:** Arduino firmware `v2.0` independently enforces latched `ESTOP`, the `5 cm` ultrasonic obstacle floor, `2 s` max pulse timeout, `3 s` serial comms watchdog, and AVR `WDTO_2S` hardware watchdog reset.

---

## 3. Multi-Stage Perception, Verification & Failover Pipeline

![FEF-AI 4SD Multi-Stage Perception Pipeline](diagrams/perception_pipeline.png)

All deployed runtime models execute directly via **OpenCV `cv2.dnn` (ONNX) + NumPy** on Raspberry Pi 5 without `torch`, `onnxruntime`, or `ultralytics` installed:

| Stage | Module / Artifact | Size / Latency | Responsibility & Guarantees |
|---|---|---|---|
| **Stage 1 Primary** | [`OnnxBoxBackend`](../main/vision/vial_detector.py) · `vial_detector.onnx` + `.json` (`v7_yolo11n_640_vial_dod_refined`) | `10.11 MB` (`640px`) · `37.9 ms` CPU | Detects `Vial` vs `DOD` (`mAP50=0.995`, `mAP50-95=0.995`, `0` FP on val & unseen test). `vial_detector.json` auto-syncs `imgsz`, `names`, and `version`. |
| **Stage 1 Backup** | [`OnnxBoxBackend`](../main/vision/vial_detector.py) · `vial_detector_ssd.onnx` + `.json` (`backup_ssdlite320_mobilenetv3_vial_dod`) | `8.55 MB` (`320px`) · `16.15 ms` CPU | Non-YOLO `SSDLite320-MobileNetV3-Large` with custom vial anchors (`[0.10..1.0]`, `SSDMatcher(0.40)`) & baked Layout B `(1, 6, 3234)` export (`mAP50=0.995`, `100%` Vial/DOD recall, `0` FP on val & test). Activates automatically if `vial_model` is missing/corrupt, or explicitly via `vision.vial_use_backup: true` (`vision.backend_role`). |
| **Stage 1B Verifier** | [`VialEmbedVerifier`](../main/vision/vial_embedder.py) · `vial_embedder.onnx` + `vial_embeddings.npz` | `8.46 MB` (`128px`) + `165 KB` bank | Frozen `MobileNetV2` (`1280`-d L2) cosine/margin gate (`54` Vial / `24` DOD training prototypes; `min_vial_sim=0.597`, `min_margin=0.185`). Demotes **unseen** OOD distractors to `oods` (`ood_source="embedder"`). |
| **Tracking & Stage 2 OCR** | [`TrackedVialDetector`](../main/vision/vial_detector.py) · [`ByteTracker`](../main/vision/bytetrack.py) · [`CompositeDigitReader`](../main/vision/seq_ocr.py) (`label_crnn.onnx` + `printed_digits.onnx`) | `1.30 MB` (`32×96`) + `96 KB` (`28×28`, `0.69 ms`) | Persistent IDs with read-once temporal voting (`3` votes / `7` window, audit every `10` frames) over all `123` valid workbench IDs (`1–714`), fusing segmentation-free `CRNN-CTC` and 3-layer `DigitCNN` (`ocr_backend`: `"ensemble"` \| `"crnn"` \| `"cnn"`). |
| **Stage 3 Projection** | [`WorkbenchOverlay`](../main/vision/workbench.py) · [`data/workbench_map.json`](../data/workbench_map.json) | `29 KB` map · `5.35 ms` CPU | Matches engraved workbench nodes (`11` pink, `11` blue, `4` red, `74` green, `23` grey) via HSV + RANSAC homography (`41` inliers, `2.39 px` RMSE) to project target drop bullseyes for `ArmIK`. |

---

## 4. Codebase Structure

| Path | Role | Key Details |
|---|---|---|
| [`run.py`](../run.py) | CLI entry point | `--simulate`, `--autostart`, `--console`, `--display`, `--port`, `--token`, `--camera`, `--duration`; rotating `data/logs/robot.log` |
| [`config.json`](../config.json) | Runtime configuration | Merged over `DEFAULTS` in `main/core/settings.py` + `.env` (`ROBOT_TOKEN`, `ROBOT_PORT`) |
| [`.env.example`](../.env.example) | Environment template | `ROBOT_TOKEN`, `ROBOT_PORT`, `OMP_NUM_THREADS`, `OPENBLAS_NUM_THREADS` |
| [`Dockerfile`](../Dockerfile) / [`docker-compose.yml`](../docker-compose.yml) | Container packaging | Multi-target ARM64/host Docker (`sim` and `pi` profiles + Cloudflare `tunnel`) |
| [`package.json`](../package.json) | Dev CSS build deps | `tailwindcss` + `@tailwindcss/cli` (`v4.3.5`) for compiling offline `main/static/assets/app.css` |
| `arduino/robot/` | UNO firmware & Wokwi | `robot.ino` (`v2.0`), `diagram.json`, `libraries.txt`, `wokwi.toml`, `wokwi_test.yaml`, [`arduino/info.md`](../arduino/info.md) |

### `main/` Package (`5` Subpackages + `app.py` + Tailwind Dashboard)

| Layer | Module | Responsibility |
|---|---|---|
| **Orchestration & Core** | [`main/app.py`](../main/app.py), [`main/core/settings.py`](../main/core/settings.py), [`main/core/memory.py`](../main/core/memory.py), [`main/core/safety.py`](../main/core/safety.py), [`main/core/registry.py`](../main/core/registry.py) | `Robot` lifecycle & telemetry (`vision.backend_role`, `vision.backup_model_ready`), `.env` loader, `DEFAULTS` + `validate()`, SQLite `Memory`, `SafetyGuard`, simulation-only slot gating (`ObjectRegistry`) |
| **Hardware & Sim** | [`main/hardware/serial_link.py`](../main/hardware/serial_link.py), [`main/hardware/pca9685.py`](../main/hardware/pca9685.py), [`main/hardware/arm.py`](../main/hardware/arm.py), [`main/hardware/ik.py`](../main/hardware/ik.py), [`main/hardware/rgb_light.py`](../main/hardware/rgb_light.py), [`main/hardware/sim.py`](../main/hardware/sim.py) | Thread-safe `ArduinoLink` (`serial_for_url` + auto-reconnect + `BOOT` replay), proportional `ArmController`, `ArmIK`, `StatusLight`, 2D `SimWorld` |
| **Vision & Workbench** | [`main/vision/system.py`](../main/vision/system.py), [`main/vision/vial_detector.py`](../main/vision/vial_detector.py), [`main/vision/vial_embedder.py`](../main/vision/vial_embedder.py), [`main/vision/printed_digits.py`](../main/vision/printed_digits.py), [`main/vision/seq_ocr.py`](../main/vision/seq_ocr.py), [`main/vision/workbench.py`](../main/vision/workbench.py), [`main/vision/bytetrack.py`](../main/vision/bytetrack.py), [`main/vision/handwritten.py`](../main/vision/handwritten.py), [`main/vision/digits.py`](../main/vision/digits.py), [`main/vision/targeting.py`](../main/vision/targeting.py), [`main/vision/plate_row.py`](../main/vision/plate_row.py) | `CameraManager`, Primary/Backup `OnnxBoxBackend` failover, `TrackedVialDetector` + `VialEmbedVerifier`, `CompositeDigitReader` (`DigitCNN` + `CRNN-CTC`), `WorkbenchOverlay`, `ByteTracker`, `ClickTargeting`, `PlateRow` (plate front row + edge) |
| **Autonomy & Nav** | [`main/autonomy/controller.py`](../main/autonomy/controller.py), [`main/autonomy/mission.py`](../main/autonomy/mission.py), [`main/autonomy/monitor.py`](../main/autonomy/monitor.py), [`main/autonomy/navigation.py`](../main/autonomy/navigation.py), [`main/autonomy/planner.py`](../main/autonomy/planner.py), [`main/autonomy/commands.py`](../main/autonomy/commands.py), [`main/autonomy/local_llm.py`](../main/autonomy/local_llm.py) | `RobotController` (`pick_at`/`place_at` + pose fallback), 14-state autonomous + 6-state click missions, `FailureMonitor`, `Navigator` (`5 cm` A* grid), 3-digit planner & Ollama reasoner |
| **Interface & Web** | [`main/interface/webapp.py`](../main/interface/webapp.py), [`main/interface/speech.py`](../main/interface/speech.py), [`main/interface/voice.py`](../main/interface/voice.py) | Flask SSE/REST/MJPEG app + ES-modular Tailwind v4 UI (`main/static/`), Whisper/Vosk STT, Piper/espeak-ng TTS |

### `tools/`, `scripts/`, `tests/`, `output/`, `docs/`
* **`tools/` (`4` subpackages, `24` scripts):**
  * `tools/data/` (`7`): `extract_workbench_map.py`, `prepare_vial_dod_dataset.py`, `build_workbench_dataset.py`, `build_vial_ood_dataset.py`, `fetch_ood_dataset.py`, `generate_dataset.py`, `make_yolo_dataset.py`.
  * `tools/train/` (`8`): `train_yolo.py`, `train_ssdlite.py`, `build_vial_embeddings.py`, `train_printed_cnn.py`, `train_seq_ocr.py`, `train_printed_digits.py`, `train_handwritten.py`, `train_digit_model.py`.
  * `tools/eval/` (`4`): `evaluate_vial_pipeline.py`, `evaluate_detector.py`, `test_vial_frame.py`, `archive_results.py`.
  * `tools/hardware/` (`5`): `wiring_test.py`, `calibrate_arm.py`, `calibrate_ik.py`, `ik_pick.py`, `ros2_observer.py`.
* **`scripts/` (`3` subdirs, `16` files):**
  * `scripts/setup/` (`7`): `install.sh`, `setup_pi.sh`, `setup_arduino.sh`, `setup_voice.sh`, `setup_ollama.sh`, `setup_tunnel.sh`, `setup_ui.sh`.
  * `scripts/ops/` (`6`): `start_robot.sh`, `dev_sim.sh`, `webots_sim.sh`, `start_tunnel.sh`, `deploy_to_pi.sh`, `fef4sd-robot.service`.
  * `scripts/dev/` (`5`): `check.sh`, `doctor.sh`, `build_ui.sh`, `train_pipeline.sh`, `webots_check.sh`.
* **`tests/` (`8` files, `83` passing tests + `1` hardware-optional skip):** `test_robot.py`, `test_master_spec.py`, `test_monitor.py`, `test_click_target.py`, `test_ik.py`, `test_phase1_vision_data.py`, `test_phase3_4_vision_workbench.py`, `test_phase5_integration.py`.
* **`output/`, `data/`, `docs/`:** `output/models/` (gitignored binaries, runtime bind-mounted in Docker); [`output/results/`](../output/results/README.md) (tracked training curves & reports for `v1`–`v7` + `backup_ssdlite320_mobilenetv3`); `data/workbench_map.json` (`123` nodes), `data/assets/`, `data/dataset_real/`; `docs/` (`ARCHITECTURE.md`, `DOCUMENTATION.md`, `diagrams/`).

---

## 5. Mission State Machine & Multi-Layer Safety

```text
IDLE ──► SEARCH ──(unread)──► DETECT ──(confirmed)──► TRACK ──► APPROACH ──► ALIGN ──► PICK (IK, wrist grasp check)
           ▲                                            ▲            │                             │
           │                                            └──(detour)──┘ (A* on obstacle)            ▼
        VERIFY ◄── DROP (WorkbenchOverlay + IK) ◄── TRANSPORT (find slot → go to spot) ◄───────────┘
           │
           └──(all done / max sweeps)──► COMPLETE ──(optional)──► RETURN_HOME ──► IDLE
```

| Hazard / Rule | Arduino Firmware (`robot 2.0`) | Raspberry Pi (`safety.py`, `controller.py`, `serial_link.py`, `monitor.py`) |
|---|---|---|
| **Obstacle ahead** | Non-blocking `PCINT9` sonar (`30 ms` cadence); blocks/aborts forward & arcing `DRV` below `activeLimit()` (hard floor `5.0 cm`) with `OBSTACLE` | `SafetyGuard._drive()` enforces `obstacle_stop_cm` (`10 cm`) / `approach_min_cm` (`5 cm`); `Speaker` announces obstacle |
| **Emergency Stop** | `ESTOP` cuts PWM immediately (bypasses slew ramp), emits `MOVE_DONE("estop")` if moving, latches until `CLEAR` | `SafetyGuard.trigger_estop()` latches; `ArmController.hold()` freezes servos; cleared only via `web`/`cli` |
| **Comms / Crash Loss** | `COMM_TIMEOUT_MS = 3000 ms` stops moves; AVR `WDTO_2S` watchdog resets hung MCU safely | `_sensor_loop()` checks `comms_watchdog_s` (`2.0 s`); `ArduinoLink` auto-reconnects USB and replays `MAP`/`TRIM`/`LIM` on `BOOT` |
| **Smooth Vial Motion** | `10 ms` / `±30` PWM slew-rate ramp on `DRV` + per-motor `TRIM` balancing | `ArmController.move_to()` proportional interpolation so all 4 arm joints finish together; `max_pulse_ms = 1500 ms` |
| **Low Battery** | 8-sample EMA on `BATT_PIN` (`A2`) every `50 ms` | `battery.enabled` gate; pauses mission & refuses drives below `min_battery_pct` (`8%`) |
| **AI & Execution Safety** | — | `source="ai"` restricted to `AI_ALLOWED = {"mode", "mission", "status", "stop"}`; `FailureMonitor` detects 5 anomalies |

---

## 6. Web Dashboard & HTTP/SSE API (`main/interface/webapp.py`)

Frontend assets are built offline into [`main/static/assets/app.css`](../main/static/assets/app.css) and ES modules under `main/static/assets/` (`script-src 'self'`), keeping zero runtime CDN or Node dependencies on the Pi. Protected routes require `X-Token` or `?t=<ROBOT_TOKEN>` (`10` failures / `60 s` IP rate limit).

| Method & Path | Auth | Purpose |
|---|---|---|
| `GET /`, `/classic`, `/assets/*`, `/healthz` | Public | Offline Tailwind v4 dashboard, legacy UI fallback, cached static CSS/JS (`max_age=300`), health probe |
| `GET /api/events` | Token | Server-Sent Events (`state` + incremental `logs` at `0.3 s` / `0.6 s`; `?once=1` for single-shot read) |
| `GET /video.mjpg`, `/api/snapshot.jpg` | Token | Annotated MJPEG stream (`?fps=1..30`, default `15`, exits cleanly on shutdown) and JPEG frame snapshot (`?download=1`) |
| `GET /api/state`, `/api/logs` | Token | JSON telemetry snapshot (`vision.model_version`, `vision.backend_role`, `vision.backup_model_ready`, `vision.embedder_ready`, `vision.ocr_backend`, `vision.digit_reader_ready`, `vision.ood_count`, `workbench`, `mission`, `registry`, `map`) & SQLite event logs |
| `GET /api/workbench/map`, `POST /api/workbench` | Token | Returns `123` workbench blueprint nodes; toggles `overlay`, locks homography (`lock`), sets `target_id` bullseye, switches `camera` (`front`/`wrist`), or fits 4-point `anchors` |
| `POST /api/mode`, `/api/mission`, `/api/estop`, `/api/estop/clear` | Token | Mode switching (`auto`/`manual`), mission lifecycle, and E-stop control |
| `POST /api/manual`, `/api/joystick`, `/api/servo`, `/api/pose`, `/api/click`, `/api/home/set` | Token | Deadman joystick / `WASD` pulses, PCA9685 jog/presets, click-to-target, and navigator origin reset |
| `POST /api/vials/forget` | Token | MANUAL only, from a person (web or keyboard): drops remembered vials the front camera has not seen in the last 1.5 s. A vial behind the robot is never re-sighted, so its keep-out uncertainty keeps growing until it blocks turning and reversing. Vials in view still block. The action is logged as a safety event. The joystick and WASD controls now show why a drive was refused (once per reason every 2 s). |
| `POST /api/planner`, `/api/command` | Token | Natural-language command parser and validated Ollama/rule planner |
