# FEF-AI 4SD Robot — System Documentation & Changelog

> **Cross-References:** [`docs/ARCHITECTURE.md`](ARCHITECTURE.md) · [`output/results/README.md`](../output/results/README.md) · [`arduino/info.md`](../arduino/info.md)

---

# Part I — Operator & Developer Reference

## 1. Quick Start Modes

| Mode | Command | Notes |
|---|---|---|
| **Local Simulator + UI** | `./scripts/ops/dev_sim.sh --bottles 4 --autostart --console` | Loads `.env`, opens UI at `http://localhost:8080/?t=<ROBOT_TOKEN>` (add `--watch-css` while editing UI) |
| **Webots 3D Simulator** | `./scripts/ops/webots_sim.sh --console` | Starts Webots R2027a with the workbench + robot, waits for the robot bridge, then runs `run.py --webots` (UI at `http://localhost:8080/?t=<ROBOT_TOKEN>`). Closing Webots or Ctrl-C stops both. Checks: `./scripts/dev/webots_check.sh`. Details: [SIMULATION.md](SIMULATION.md) |
| **Docker Simulator** | `docker compose up -d --build` | `fef4sd-robot:sim` (`837 MB`), bind-mounts `./output/models:ro` and `./config.json:ro` |
| **Docker Hardware (Pi 5)** | `docker compose --profile pi up -d --build` | `fef4sd-robot:pi` (`938 MB`), passes `/dev` I2C/serial/camera/GPIO; optional `--profile tunnel` runs Cloudflare HTTPS |
| **Raspberry Pi 5 Native** | `./scripts/setup/setup_pi.sh --install-service` | Installs OS deps + `uv` `.venv`, creates `.env` with random `ROBOT_TOKEN`, enables `fef4sd-robot.service` |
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
* **`motors`:** `"map": ["L-", "L-", "R-", "R-"]` (measured via `tools/hardware/wiring_test.py`) and `"trim": [1.0, 1.0, 1.0, 1.0]` (`0.50..1.25`, pushed to Arduino `robot 2.0` at startup).
* **`battery`:** `"enabled": true` (set `false` on the bench if Arduino `A2` divider is unwired so floating ADC values never latch `low_battery`).
* **`vision`:** `"detector": "vial"` (Raspberry Pi 5 hardware default, accepting all `123` workbench IDs with `valid_bottles: null`), `threads: 3`, `confidence_threshold: 0.35`, and the active ONNX pipeline keys:
  * **Stage 1 Primary & Backup:** `"vial_model": "output/models/vial_detector.onnx"` (`yolo_imgsz: 640`, auto-synced from `vial_detector.json`), `"vial_backup_model": "output/models/vial_detector_ssd.onnx"`, and `"vial_use_backup": false` (set `true` to force SSDLite320; `VisionSystem` also fails over automatically if primary is missing/corrupt).
  * **Stage 1B Visual Verifier:** `"vial_embedder_enabled": true`, `"vial_embedder_model": "output/models/vial_embedder.onnx"`, `"vial_embedder_bank": "output/models/vial_embeddings.npz"`.
  * **Stage 2 OCR:** `"printed_digit_model": "output/models/printed_digits.onnx"`, `"seq_ocr_model": "output/models/label_crnn.onnx"`, `"ocr_backend": "ensemble"` (`"ensemble"` | `"crnn"` | `"cnn"`).
* **`cameras` & `workbench`:** `"front"` active by default, `"wrist"` (`enabled: false`) read on demand by the pick grasp check (the mission keeps `"front"` active in every state for the vial keep-out map); `workbench.map_path: "data/workbench_map.json"`, `max_reproj_px: 4.0`.
* **`arm.ik`:** Geometry & floor calibration file (`data/ik_homography.json`), used automatically by `RobotController.pick_at()` / `place_at()` with graceful pose fallback.

---

## 3. Perception, Verification & Training Pipeline

![FEF-AI 4SD Perception Pipeline](diagrams/perception_pipeline.png)

Run the primary Stage 1 + Stage 2 local training & evaluation pipeline (auto-detecting Apple Silicon `mps` when available):

```bash
./scripts/dev/train_pipeline.sh
```

And to train or refresh the supporting modules independently:
```bash
.venv/bin/python tools/train/train_ssdlite.py --device mps --epochs 140      # Stage 1 backup (SSDLite320)
.venv/bin/python tools/train/build_vial_embeddings.py                        # Stage 1B MobileNetV2 bank
.venv/bin/python tools/train/train_seq_ocr.py --device mps --epochs 45       # Stage 2 CRNN-CTC reader
```

### Hardware Model Artifacts & Failover Table

| Role | Model / Artifact | Size | Input / Output | Runtime Mode & Failover |
|---|---|---:|---|---|
| **Stage 1 Primary** | `output/models/vial_detector.onnx` + `.json` | `10.11 MB` | `640×640` → `['DOD', 'Vial']` | Default (`vision.backend_role = "primary"`); metadata auto-syncs `imgsz` & `version` |
| **Stage 1 Backup** | `output/models/vial_detector_ssd.onnx` + `.json` | `8.55 MB` | `320×320` → `(1, 6, 3234)` | Auto-failover if primary is missing/corrupt, or forced via `vision.vial_use_backup = true` |
| **Stage 1B Embedder** | `output/models/vial_embedder.onnx` + `vial_embeddings.npz` | `8.46 MB` + `165 KB` | `128×128` → `1280`-d L2 | Cosine/margin gate (`min_sim=0.597`, `min_margin=0.185`); demotes unseen OODs |
| **Stage 2 OCR (`CNN`)** | `output/models/printed_digits.onnx` | `96 KB` | `28×28` gray → `0..9, x` | Fast glyph classifier (`0.69 ms` CPU); part of `ocr_backend = "ensemble"` |
| **Stage 2 OCR (`CRNN`)** | `output/models/label_crnn.onnx` | `1.30 MB` | `32×96` gray → CTC `11` | Segmentation-free sequence reader for glared/touching digits; primary partner in `"ensemble"` |

### Verified Apple M4 Pro (`mps`) Training & Benchmark Results
1. **Stage 1 Primary (`v7_yolo11n_640_vial_dod_refined`, `YOLO11n` Detect, `imgsz=640`, 220 epochs, `nc=2: ['DOD', 'Vial']`):**
   - Trained strictly on the 16 real Roboflow images (`data/dataset_vial_dod/`: `11` train, `3` val, `2` test; balanced `batch=6/nbs=6`, `lr0=0.0005`, `warmup=15`, `close_mosaic=70`).
   - Achieved **`mAP50 = 0.995`**, **`mAP50-95 = 0.995`** (`100%` `Vial` recall, `100%` `DOD` recall, `0` `DOD -> Vial` FP, ONNX `mean_iou = 0.9712`, `mean_conf = 0.9606` across all `52` objects).
   - Exported to `output/models/vial_detector.onnx` (`10.11 MB`, OpenCV `cv2.dnn`) + `output/models/vial_detector.json`.
2. **Stage 1 Backup (`backup_ssdlite320_mobilenetv3_vial_dod`, [`tools/train/train_ssdlite.py`](../tools/train/train_ssdlite.py)):**
   - `SSDLite320-MobileNetV3-Large` (`140` epochs on `mps`, `best_epoch=70`, vial anchors `[0.10..1.0]`, `SSDMatcher(0.40)`), exporting `output/models/vial_detector_ssd.onnx` (`8.55 MB`, **`16.15 ms`** CPU latency, `prob_max_diff=7.7e-07`, `box_max_diff_px=0.000244`) + `.json`, archived in [`output/results/backup_ssdlite320_mobilenetv3/`](../output/results/backup_ssdlite320_mobilenetv3/README.md).
   - Achieves **`mAP50 = 0.995`**, **`F1 = 1.0`**, **`100%` Vial recall**, **`100%` DOD recall**, and **`0` FP** across `train` (`27/27`, `mean_iou=0.918`), `valid` (`4/4`, `mean_iou=0.8237`), and unseen `test` (`6/6`, `mean_iou=0.8754`).
3. **Stage 1B Visual Embedding OOD Verifier ([`tools/train/build_vial_embeddings.py`](../tools/train/build_vial_embeddings.py)):**
   - Frozen ImageNet `MobileNetV2` ONNX (`8.46 MB`) + `54` Vial / `24` DOD prototype vectors built strictly from `data/dataset_vial_dod/train` (`11` images), rejecting unseen distractors when cosine similarity or margin falls below `0.597` / `0.185`.
4. **Stage 2 OCR Ensemble (`DigitCNN` [`tools/train/train_printed_cnn.py`](../tools/train/train_printed_cnn.py) + `CRNN-CTC` [`tools/train/train_seq_ocr.py`](../tools/train/train_seq_ocr.py)):**
   - 3-layer `DigitCNN` (`96 KB` ONNX, `0.69 ms` CPU, `0.9747` val accuracy, `61/61` printed eval, `bottle_source.jpg -> 12` at `conf=0.972`, `6/6` unseen test vials) paired via [`CompositeDigitReader`](../main/vision/seq_ocr.py) with segmentation-free `CRNN-CTC` (`1.30 MB` ONNX) for glare-heavy/touching digit labels.
5. **Stage 3 (`WorkbenchOverlay`) & End-to-End Evaluation ([`tools/eval/evaluate_vial_pipeline.py`](../tools/eval/evaluate_vial_pipeline.py)):**
   - On `data/assets/workbench.jpg` + stamped vials (`6`, `26`, `407`) + inhaler `ood` cutout: **`3/3` vials read accurately**, `ood` rejected (`0.893`), `WorkbenchOverlay` locked with **`41` inliers** and **`2.39 px` RMSE**.
   - Host CPU latencies (`cv2.dnn`): Stage 1 Primary **`37.89 ms`** (Backup **`16.15 ms`**), Stage 2 `DigitCNN` **`0.69 ms`**, Stage 3 **`5.35 ms`**.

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

## 17–18 December 2026 — Pi 5 Migration, Stage 1 `v4`–`v7`, Embedding OOD Gate, CRNN-CTC Ensemble, `SSDLite320` Backup & Repo Modularization

* **Stage 1 Primary (`YOLO11n@640` `Vial` vs `DOD`) & Real-Data Discipline:**
  * Trained and archived [`v4_final_vials_only`](../output/results/v4_final_vials_only/README.md), [`v5_yolo11n_640_tuned`](../output/results/v5_yolo11n_640_tuned/README.md), [`v6_yolo11n_640_vial_dod`](../output/results/v6_yolo11n_640_vial_dod/README.md), and [`v7_yolo11n_640_vial_dod_refined`](../output/results/v7_yolo11n_640_vial_dod_refined/README.md) strictly on the 16 real Roboflow images (`data/dataset_vial_dod/`), reaching **`mAP50 = 0.995`**, **`mAP50-95 = 0.995`**, and **`0` FP**.
  * Added companion `vial_detector.json` metadata auto-sync in [`OnnxBoxBackend`](../main/vision/vial_detector.py), opened `valid_bottles` / `valid_slots` to all `123` workbench IDs (`null`), and extended `rule_plan()` in [`main/autonomy/planner.py`](../main/autonomy/planner.py) to 3-digit bottle IDs (`1–714`).
* **Stage 1B Visual Embedding OOD Verifier & Stage 2 `CRNN-CTC` OCR Ensemble:**
  * Added [`main/vision/vial_embedder.py`](../main/vision/vial_embedder.py) and [`tools/train/build_vial_embeddings.py`](../tools/train/build_vial_embeddings.py) (`MobileNetV2` ONNX `8.46 MB` + `54` Vial / `24` DOD prototype bank `vial_embeddings.npz`) to reject unseen OOD objects (`ood_source="embedder"`).
  * Added [`main/vision/seq_ocr.py`](../main/vision/seq_ocr.py) (`SeqLabelOCR` + `CompositeDigitReader`) and [`tools/train/train_seq_ocr.py`](../tools/train/train_seq_ocr.py), combining segmentation-free `CRNN-CTC` (`label_crnn.onnx`, `1.30 MB`) with the 3-layer `DigitCNN` (`printed_digits.onnx`, `96 KB`) via `vision.ocr_backend`.
* **Stage 1 Non-YOLO Backup (`SSDLite320-MobileNetV3-Large`) & Automatic Failover:**
  * Created [`tools/train/train_ssdlite.py`](../tools/train/train_ssdlite.py) with vial-tuned anchors (`[0.10..1.0]`, `SSDMatcher(0.40)`) and baked Layout B `(1, 6, 3234)` ONNX export (`vial_detector_ssd.onnx`, `8.55 MB`, **`16.15 ms`** CPU, **`mAP50 = 0.995`**, **`0` FP** across val/test), archived in [`output/results/backup_ssdlite320_mobilenetv3/`](../output/results/backup_ssdlite320_mobilenetv3/README.md).
  * Wired automatic primary-missing failover and `vision.vial_use_backup` override into [`VisionSystem`](../main/vision/system.py), [`Robot.state()`](../main/app.py), [`deploy_to_pi.sh`](../scripts/ops/deploy_to_pi.sh), [`doctor.sh`](../scripts/dev/doctor.sh), and [`start_robot.sh`](../scripts/ops/start_robot.sh).
* **Dashboard UX, Raspberry Pi 5 Migration & Repo Organization:**
  * Migrated host documentation, setup/ops scripts, and vision stack to **Raspberry Pi 5**; gated floor-map slots to simulation-only via [`ObjectRegistry`](../main/core/registry.py).
  * Upgraded UI with Excel-style quadrant card resizing, pan/zoom floor & workbench canvases, exact 4-ring geometry, edge-number visibility toggles, return link from `/classic`, custom SVG logo, and ES-modular JS under `main/static/assets/`.
  * Organized `main/` (`5` subpackages), `tools/` (`4` subpackages: `data`, `train`, `eval`, `hardware`), `scripts/` (`3` subdirs: `setup`, `ops`, `dev`), and added technical diagrams in [`docs/diagrams/`](diagrams/system_architecture.png).
  * Test suite expanded to **`83` passing tests (`1` hardware-optional skip)** in [`tests/`](../tests/test_phase5_integration.py).

---

## 16 December 2026 — Workbench Vision, `ArmIK`, Tailwind UI, Scripts, Docker, Firmware `v2.0` & Wokwi

* **Arduino UNO Firmware `v2.0` & Wokwi Simulation (`arduino/robot/`):**
  * Relocated firmware sketch to [`arduino/robot/robot.ino`](../arduino/robot/robot.ino) (`FW_NAME = "robot 2.0"`), rewrote [`arduino/info.md`](../arduino/info.md), and updated all references across code and docs.
  * Added **PCINT9 (`A1`) non-blocking sonar** (`30 ms` cadence / `15 ms` timeout, ~`90 ms` 3-sample median), **10 ms PWM slew-rate ramping** (`STOP`/`ESTOP`/`OBSTACLE` stay instantaneous), **`TRIM <t1> <t2> <t3> <t4>`**, **AVR `WDTO_2S` hardware watchdog**, **8-sample EMA `batt_adc`**, `lineDrop` buffer-overflow drain, `strtod` validation on `LIM`, `MOVE_DONE` events on `STOP`/`ESTOP`, and `"fw"` in `STATUS?`.
  * Built Wokwi simulation (`diagram.json` modeling `AFMotor` `74HC595` + M1–M4 LEDs + `HC-SR04` + battery pot, `libraries.txt`, `wokwi.toml` with `rfc2217ServerPort = 4000`, `wokwi_test.yaml`).
  * Upgraded [`main/hardware/serial_link.py`](../main/hardware/serial_link.py) with `serial.serial_for_url` (`rfc2217://` support), `self._cond`-guarded `status()`, `set_motor_trim()`, USB auto-reconnect, and automatic `MAP`/`TRIM`/`LIM` replay on `BOOT`.
  * Added `motors.trim` validation (`0.50..1.25`) and `battery.enabled` gate in [`main/core/settings.py`](../main/core/settings.py), [`config.json`](../config.json), and [`main/autonomy/controller.py`](../main/autonomy/controller.py).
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
