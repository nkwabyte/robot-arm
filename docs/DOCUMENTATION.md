# FEF-AI 4SD Robot — System Documentation & Changelog

> **Cross-References:** [`docs/ARCHITECTURE.md`](ARCHITECTURE.md) · [`docs/vision_model_plan.md`](vision_model_plan.md) · [`docs/scratchpad.md`](scratchpad.md) · [`arduino/info.md`](../arduino/info.md)

---

# Part I — Operator & Developer Reference

## 1. Quick Start Modes

| Mode | Command | Notes |
|---|---|---|
| **Local Simulator + UI** | `./scripts/dev_sim.sh --bottles 4 --autostart --console` | Loads `.env`, opens UI at `http://localhost:8080/?t=<ROBOT_TOKEN>` (add `--watch-css` while editing UI) |
| **Docker Simulator** | `docker compose up -d --build` | `fef4sd-robot:sim` (`837 MB`), bind-mounts `./output/models:ro` and `./config.json:ro` |
| **Docker Hardware (Pi 5)** | `docker compose --profile pi up -d --build` | `fef4sd-robot:pi` (`938 MB`), passes `/dev` I2C/serial/camera/GPIO; optional `--profile tunnel` runs Cloudflare HTTPS |
| **Raspberry Pi 5 Native** | `./scripts/setup_pi.sh --install-service` | Installs OS deps + `uv` `.venv`, creates `.env` with random `ROBOT_TOKEN`, enables `fef4sd-robot.service` |
| **Wokwi Virtual UNO** | [`arduino/robot/diagram.json`](../arduino/robot/diagram.json) | Models UNO + HW-130 `74HC595` + M1–M4 LEDs + `HC-SR04` + Battery Pot; bridges Python via `rfc2217://localhost:4000` |

> **Important `uv` Note:** If extra tools (such as `label-studio` or PyTorch/Ultralytics) are installed via `uv pip install` outside `uv.lock`, run commands with `uv run --no-sync ...` or `.venv/bin/python ...` so `uv` does not revert local packages.

---

## 2. Environment & Key Configuration

Copy `.env.example` to `.env` (gitignored). `main/core/settings.py` loads `.env` automatically via `_load_dotenv()` (`os.environ.setdefault`) whenever `load_config()` runs:

```ini
ROBOT_TOKEN=change-me-please   # Web & API auth token (overridden by --token or non-empty config.json)
ROBOT_PORT=8080                # Flask HTTP port & start_tunnel.sh target
OMP_NUM_THREADS=3              # Reserve 1 Raspberry Pi 5 core for serial, web & safety
OPENBLAS_NUM_THREADS=3
PYTHONUNBUFFERED=1
```

Key sections in [`config.json`](../config.json):
* **`motors`:** `"map": ["L-", "L-", "R-", "R-"]` (measured via `tools/wiring_test.py`) and `"trim": [1.0, 1.0, 1.0, 1.0]` (`0.50..1.25`, pushed to Arduino `robot 2.0` at startup).
* **`battery`:** `"enabled": true` (set `false` on the bench if Arduino `A2` divider is unwired so floating ADC values never latch `low_battery`).
* **`vision`:** `"detector": "vial"` (Raspberry Pi 5 hardware default using Stage 1 `"vial_model": "output/models/vial_detector.onnx"` + `vial_detector.json` at `yolo_imgsz: 640`, `confidence_threshold: 0.35`, and Stage 2 `"printed_digit_model": "output/models/printed_digits.onnx"`, `threads: 3`, accepting all 123 workbench IDs) or `"handwritten"` (`--simulate` / desktop fallback).
* **`cameras` & `workbench`:** `"front"` active by default, `"wrist"` (`enabled: false`) state-gated for `ALIGN`/`PICK`/`DROP`/`VERIFY`; `workbench.map_path: "data/workbench_map.json"`, `max_reproj_px: 4.0`.
* **`arm.ik`:** Geometry & floor calibration file (`data/ik_homography.json`), used automatically by `RobotController.pick_at()` / `place_at()` with graceful pose fallback.

---

## 3. Three-Stage Perception & Training Pipeline

Run the full local training & evaluation pipeline (auto-detecting Apple Silicon `mps` when available):

```bash
./scripts/train_pipeline.sh
```

### Verified Apple M4 Pro (`mps`) Training & Benchmark Results
1. **Stage 1 (`v7_yolo11n_640_vial_dod_refined`, `YOLO11n` Detect, `imgsz=640`, 220 epochs, `nc=2: ['DOD', 'Vial']`):**
   - Trained strictly on the 16 real Roboflow images (`data/dataset_vial_dod/`: `11` train, `3` val, `2` test; balanced `batch=6/nbs=6`, `lr0=0.0005`, `warmup=15`, `close_mosaic=70`).
   - Achieved **`mAP50 = 0.995`**, **`mAP50-95 = 0.995`** (`100%` `Vial` recall, `100%` `DOD` recall, `0` `DOD -> Vial` FP, ONNX `mean_iou = 0.9712`, `mean_conf = 0.9606` across all `52` objects).
   - Exported to `output/models/vial_detector.onnx` (`10.11 MB`, OpenCV `cv2.dnn`) + `output/models/vial_detector.json`.
2. **Stage 2 (Upgraded 3-Layer `DigitCNN` ONNX, `tools/train/train_printed_cnn.py`):**
   - Architecture: `Conv(1->16)->BN->ReLU->Pool -> Conv(16->32)->BN->ReLU->Pool -> Conv(32->64)->BN->ReLU->AvgPool -> Dropout(0.15) -> Linear(64, 11)` (`0..9` + `'x'`), trained on printed fonts + real Roboflow train vial crops & `data/dataset_real/bottles/`.
   - Validation accuracy: **`0.9747`**; ONNX size: **`96 KB`** (`24,123` params, PyTorch/`cv2.dnn` max diff `8.82e-06`); `PrintedDigitReader` end-to-end eval: **`61/61 (100.0%)`**, `bottle_source.jpg -> 12 (conf=0.972)`, and **`6/6 (100.0%)`** on unseen Roboflow `test` vials.
3. **Stage 3 (`WorkbenchOverlay`) & End-to-End Evaluation (`tools/eval/evaluate_vial_pipeline.py`):**
   - On `data/assets/workbench.jpg` + stamped vials (`6`, `26`, `407`) + inhaler `ood` cutout: **`3/3` vials read accurately**, `ood` rejected (`0.893`), `WorkbenchOverlay` locked with **`41` inliers** and **`2.39 px` RMSE**.
   - Host CPU latencies (`cv2.dnn`): Stage 1 **`37.89 ms`**, Stage 2 **`0.69 ms`**, Stage 3 **`5.35 ms`**.

4. **Stage 1 Backup Detector (`backup_ssdlite320_mobilenetv3_vial_dod`, `tools/train/train_ssdlite.py`):**
   - Architecture: `SSDLite320-MobileNetV3-Large` (`8.55 MB` ONNX, **`16.15 ms`** CPU latency) with custom vial anchors (`[0.10..1.0]`, `SSDMatcher(0.40)`) and baked Layout B `(1, 6, 3234)` export (`output/models/vial_detector_ssd.onnx` + `.json`), archived in [`output/results/backup_ssdlite320_mobilenetv3/`](../output/results/backup_ssdlite320_mobilenetv3/README.md).
   - Achieves **`mAP50 = 0.995`**, **`100%` Vial recall**, **`100%` DOD recall**, and **`0` FP** on both `valid` and unseen `test`; activates automatically via `VisionSystem` failover when `vial_detector.onnx` is missing/corrupt or explicitly via `vision.vial_use_backup = true`.

---

## 4. Operational Scripts & Testing

| Script | Purpose |
|---|---|
| [`scripts/setup/install.sh`](../scripts/setup/install.sh) | Unified cross-platform installer (`--profile auto\|pi\|dev\|train\|all`, `--with-*`, `--install-service`, `--dry-run`) |
| [`scripts/dev/doctor.sh`](../scripts/dev/doctor.sh) | Environment & hardware readiness check (Python/OpenCV CSRT, binaries, `.env`, models, `/dev` nodes, groups) |
| [`scripts/setup/setup_pi.sh`](../scripts/setup/setup_pi.sh) | Pi 5 OS setup wrapper around `install.sh --profile pi` (`--with-voice`, `--with-arduino`, `--all`, `--install-service`) |
| [`scripts/setup/setup_arduino.sh`](../scripts/setup/setup_arduino.sh) | Installs `arduino-cli`, `arduino:avr` core, `AFMotor` lib, optional `wokwi-cli`, `--compile`, `--flash` |
| [`scripts/setup/setup_voice.sh`](../scripts/setup/setup_voice.sh) | Installs OS audio libs, `--extra voice`, Piper TTS binary + `en_US-lessac-medium` voice, optional `--with-vosk` |
| [`scripts/setup/setup_ollama.sh`](../scripts/setup/setup_ollama.sh) | Installs Ollama and pulls `llm.ollama_model` from `config.json` (`qwen2.5:1.5b`) |
| [`scripts/setup/setup_tunnel.sh`](../scripts/setup/setup_tunnel.sh) | Installs `cloudflared` (ARM64/amd64/macOS) for `scripts/ops/start_tunnel.sh` |
| [`scripts/setup/setup_ui.sh`](../scripts/setup/setup_ui.sh) | Installs Tailwind CSS v4 npm deps (`npm ci`) and builds `main/static/assets/app.css` |
| [`scripts/ops/dev_sim.sh`](../scripts/ops/dev_sim.sh) | Simulated robot + web UI (`--port`, `--token`, `--bottles`, `--speed`, `--autostart`, `--console`, `--watch-css`) |
| [`scripts/ops/start_robot.sh`](../scripts/ops/start_robot.sh) | Production Pi 5 launcher with `.env`, thread caps, and non-fatal I2C/serial/camera/ONNX preflight |
| [`scripts/ops/deploy_to_pi.sh`](../scripts/ops/deploy_to_pi.sh) | `rsync` code, compiled `app.css`, and exported ONNX/NPZ models (`vial_detector*`, `vial_detector_ssd*`, `vial_embedder*`, `printed_digits.onnx`, `label_crnn.onnx`) to Pi (`--restart`, `--dry-run`) |
| [`scripts/dev/train_pipeline.sh`](../scripts/dev/train_pipeline.sh) | Full dataset (`tools/data/prepare_vial_dod_dataset.py`), `YOLO11n@640` ONNX (`v7`), upgraded 3-layer `DigitCNN`, and e2e evaluator runner |
| [`scripts/dev/build_ui.sh`](../scripts/dev/build_ui.sh) | Compiles `main/static/src/input.css` → `main/static/assets/app.css` via Tailwind CSS v4 (`--watch` supported) |
| [`scripts/ops/start_tunnel.sh`](../scripts/ops/start_tunnel.sh) | Exposes local dashboard via Cloudflare quick HTTPS tunnel (reads `ROBOT_PORT`) |
| [`scripts/dev/check.sh`](../scripts/dev/check.sh) | Pre-push check: `bash -n scripts/**/*.sh`, `+x` bits, compiled `app.css`, and full `pytest` suite |
| [`scripts/ops/fef4sd-robot.service`](../scripts/ops/fef4sd-robot.service) | Systemd service unit launching `scripts/ops/start_robot.sh` on Raspberry Pi 5 |

---

# Part II — Changelog

## 16 December 2026 — Workbench Vision, `ArmIK`, Tailwind UI, Scripts, Docker, Firmware `v2.0` & Wokwi

* **Arduino UNO Firmware `v2.0` & Wokwi Simulation (`arduino/robot/`):**
  * Relocated firmware sketch to [`arduino/robot/robot.ino`](../arduino/robot/robot.ino) (`FW_NAME = "robot 2.0"`), rewrote [`arduino/info.md`](../arduino/info.md), and updated all references across code and docs.
  * Added **PCINT9 (`A1`) non-blocking sonar** (`30 ms` cadence / `15 ms` timeout, ~`90 ms` 3-sample median), **10 ms PWM slew-rate ramping** (`STOP`/`ESTOP`/`OBSTACLE` stay instantaneous), **`TRIM <t1> <t2> <t3> <t4>`**, **AVR `WDTO_2S` hardware watchdog**, **8-sample EMA `batt_adc`**, `lineDrop` buffer-overflow drain, `strtod` validation on `LIM`, `MOVE_DONE` events on `STOP`/`ESTOP`, and `"fw"` in `STATUS?`.
  * Built Wokwi simulation (`diagram.json` modeling `AFMotor` `74HC595` + M1–M4 LEDs + `HC-SR04` + battery pot, `libraries.txt`, `wokwi.toml` with `rfc2217ServerPort = 4000`, `wokwi_test.yaml`).
  * Upgraded [`main/serial_link.py`](../main/serial_link.py) with `serial.serial_for_url` (`rfc2217://` support), `self._cond`-guarded `status()`, `set_motor_trim()`, USB auto-reconnect, and automatic `MAP`/`TRIM`/`LIM` replay on `BOOT`.
  * Added `motors.trim` validation (`0.50..1.25`) and `battery.enabled` gate in [`main/settings.py`](../main/settings.py), [`config.json`](../config.json), and [`main/controller.py`](../main/controller.py).
* **Live Server, Offline Tailwind CSS v4 Dashboard & Scripts:**
  * Compiled offline **Tailwind CSS v4** (`main/static/assets/app.css`, `23 KB`) with modular `main/static/assets/app.js`, strict `script-src 'self'` CSP, `GET /api/events` SSE stream, `GET /api/snapshot.jpg`, `GET /api/workbench/map`, `?fps=` on `/video.mjpg`, `vision.ood_count`, `FRONT/WRIST` camera switcher, 123-node interactive Workbench Blueprint map, 4-point homography calibration, hold-to-drive `WASD`, and `/classic` fallback.
  * Renamed `FEF4SD_TOKEN` / `FEF4SD_PORT` → **`ROBOT_TOKEN` / `ROBOT_PORT`** with `.env` auto-loading (`_load_dotenv`), added `.env.example`, and built operational scripts (`start_robot.sh`, `dev_sim.sh`, `setup_pi.sh`, `deploy_to_pi.sh`, `train_pipeline.sh`, `build_ui.sh`, `start_tunnel.sh`, `check.sh`, updated `fef4sd-robot.service`).
  * Added multi-target [`Dockerfile`](../Dockerfile) (`sim` / `pi`), [`docker-compose.yml`](../docker-compose.yml), and [`.dockerignore`](../.dockerignore).
* **3-Stage Perception, Workbench Overlay & Closed-Loop `ArmIK`:**
  * Built `tools/extract_workbench_map.py` (`data/workbench_map.json`, `123` nodes), `tools/build_workbench_dataset.py` (`data/dataset_vial_yolo/`), `main/vial_detector.py`, `main/printed_digits.py` (with `.onnx` + `.npz` backends & recursive wide-digit splitting), `main/workbench.py` (`WorkbenchOverlay`), `tools/train_printed_cnn.py`, and `tools/evaluate_vial_pipeline.py`.
  * Trained and exported `YOLO26n` (`output/models/vial_detector.onnx` + NCNN) and 3-layer `DigitCNN` (`output/models/printed_digits.onnx`) on Apple M4 Pro (`mps`).
  * Added state-gated `CameraManager`, proportional interpolated `ArmController`, and closed-loop `ArmIK` (`pick_at` / `place_at`) with pose fallback.
  * Test suite expanded from `59` to **`78` passing tests** across 8 test modules.

---

## 14 December 2026 — Execution Anomaly Monitor

Idea from Park, Hoshi & Kemp (2017), *A Multimodal Anomaly Detector for Robot-Assisted Feeding*: compare what the sensors show with normal execution, stop or retry as soon as they disagree, and log every anomaly (`main/monitor.py`, `FailureMonitor`). *(Earlier entries below refer to `main/` by its former package name `fef4sd/`.)*

| Failure | Detected by | Mission reaction |
|---|---|---|
| Wheels stuck / slipping | After each drive pulse `>= 200 ms` that ran full time: camera image barely changed and/or ultrasonic distance did not close (`3` pulses in a row) | Back off `400 ms`, turn `20 deg` (alternating side); `3` episodes in one state → pause |
| Bottle / slot lost from view | Lost counter (`10` frames) | Turn back toward last bearing (up to `2` tries), then `SEARCH` |
| Wrong number | Before `PICK` and `DROP`: another confirmed number is nearer aim point, or reads agree `< 60%` | Back off `600 ms` and re-read; after `2` retries skip/set down |
| Collision with platform | Ultrasonic below `approach_min_cm + 1.5 cm` after a pulse toward slot | Back off `300 ms`, then continue |
| Missed grasp | `verify_pick_by_vision` camera check | Logged as anomaly |

* Simulator (`3` bottles, seeds `1–6`): **`17/18` placed, `0` on a wrong slot** (up from `12/18`). `59` tests passing.

---

## 11 December 2026 — Click-to-Target & Inverse Kinematics

* **`fef4sd/targeting.py` (new):** `ClickTargeting` lets the operator click an object (ByteTrack bottle or GrabCut+CSRT generic target) and a destination (slot or calibrated floor point via `PixelToWorld`) and execute via `POST /api/click` + `mission` op `click`.
* **`fef4sd/ik.py`, `tools/calibrate_ik.py`, `tools/ik_pick.py`, `tests/test_ik.py`:** Analytic 4-DOF arm inverse kinematics and planar floor homography calibration.
* Simulator results: floor placement `0.6–6.6 cm` from clicked point (`6` runs); slot placement within `1 cm` (`3` runs).

---

## 8 December 2026 — v4 Navigation, ByteTrack, AI Planner & Dashboard

* **Vision & Tracking:** Added `fef4sd/bytetrack.py` (Kalman + two-stage IoU matching, centre-distance fallback off by default) and `TrackedHandwrittenDetector` (read-once with `3`-vote confirmation and periodic audit).
* **Registry & A\* Navigation:** Added `ObjectRegistry` (SQLite `objects` + exponential smoothing) and `Navigator` (`5 cm` `120×120` occupancy grid, `18 cm` inflation, A\* detouring on `±45°` obstacle scans).
* **Mission, Voice, AI Planner & Web UI:** Mission expanded to 14 states; added `AIPlanner` (Ollama/`rule_plan` bounded to `AI_ALLOWED`), `speech.py` (Whisper/Vosk + Piper/espeak-ng), rotating `data/logs/robot.log`, and the initial `FEF-AI4SD BOT CONTROL` UI (moving previous UI to `/classic`). `31` tests passing.

---

## 7 December 2026 — Handwritten Digit Recognition, Shoulder `175°`, Auto Scan

* Added `fef4sd/handwritten.py`: ink-colour split (dark pen on white paper = bottle, red marker = slot) + rotation-tolerant kNN (`HandDigitReader`), trained on `data/dataset_real/` (`47/48` leave-one-photo-out accuracy; `27/27` bottle photos).
* Increased `arm.limits.shoulder` max to **`175°`** (`pick_reach` shoulder `175`) and improved autonomous `360°` search + open-space relocation (`8/9` simulated bottles placed). `16` tests passing.

---

## 3 December 2026 — Per-Motor Map (`v1.1`), Gripper Polarity & Context Labels

* **Firmware `v1.1` & `tools/wiring_test.py`:** Added runtime `MAP <m1> <m2> <m3> <m4>` and `MOT <n> <speed> <ms>` so left/right sides and reversed polarities configure in `config.json` without rewiring.
* Fixed swapped `gripper_open` (`35`) / `gripper_closed` (`100`) angles and added context-based classification when a bottle cap is out of the camera frame (`0/15` cap-out-of-view false slots; `10/12` simulated placements).
