# FEF-AI 4SD Chemical Test-Bottle Sorting Robot

> An autonomous mobile manipulator built on Raspberry Pi 5 and Arduino UNO that detects numbered chemical test vials, rejects out-of-distribution distractors, locks onto the 123-node workbench schematic, and places each vial on its matching numbered slot.

![Platform](https://img.shields.io/badge/PLATFORM-RASPBERRY%20PI%205-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=white) ![MCU](https://img.shields.io/badge/MCU-ARDUINO%20UNO%20v2.0-00979D?style=for-the-badge&logo=arduino&logoColor=white) ![Python](https://img.shields.io/badge/PYTHON-3.11%2B-3776AB?style=for-the-badge&logo=python&logoColor=white) ![Deploy](https://img.shields.io/badge/DEPLOY-DOCKER%20%7C%20UV-2496ED?style=for-the-badge&logo=docker&logoColor=white)  
![Inference](https://img.shields.io/badge/INFERENCE-OPENCV%20DNN%20%7C%20ONNX-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white) ![Detection](https://img.shields.io/badge/DETECTION-YOLO11N%20%7C%20SSDLITE320-EA580C?style=for-the-badge&logo=pytorch&logoColor=white) ![OCR and OOD](https://img.shields.io/badge/OCR%20%26%20OOD-CRNN--CTC%20%7C%20DIGITCNN%20%7C%20MOBILENETV2-0D9488?style=for-the-badge)  
![UI](https://img.shields.io/badge/UI-FLASK%20%7C%20TAILWIND%20CSS%20V4-06B6D4?style=for-the-badge&logo=tailwindcss&logoColor=white) ![Voice and AI](https://img.shields.io/badge/VOICE%20%26%20AI-WHISPER%20%7C%20PIPER%20%7C%20OLLAMA-7C3AED?style=for-the-badge) ![Simulation](https://img.shields.io/badge/SIM-WOKWI%20%7C%20SIMWORLD-D97706?style=for-the-badge) ![Tests](https://img.shields.io/badge/TESTS-83%20PASSED-16A34A?style=for-the-badge&logo=pytest&logoColor=white)

**Core Capabilities**
- **3-Stage Vision & Tracking:** `YOLO11n@640` (`v7_yolo11n_640_vial_dod_refined` `Vial` vs `DOD` distractor rejection in OpenCV DNN ONNX + `vial_detector.json`, with automatic `SSDLite320-MobileNetV3` ONNX backup failover `vial_detector_ssd.onnx` / `vial_use_backup`), `MobileNetV2` embedding verifier, ByteTrack persistent IDs, upgraded `3-layer DigitCNN` + `CRNN-CTC` ensemble OCR (`printed_digits.onnx` + `label_crnn.onnx`, all 123 workbench labels) + handwritten digit fallback (`hand_digits.npz`), 123-node `WorkbenchOverlay` planar homography projection (`data/workbench_map.json`), and click-to-target tracking (`GrabCut` + `CSRT`).
- **Autonomous Mission & Navigation:** `SEARCH → DETECT → TRACK → APPROACH → ALIGN → PICK → TRANSPORT → DROP → VERIFY`, with ultrasonic occupancy grid + A* obstacle avoidance, closed-loop `ArmIK` (`4-DOF` proportional interpolation), dual-camera switching (`front` / `wrist`), execution anomaly monitor, and `RETURN_HOME`.
- **Live Dashboard (`FEF-AI4SD BOT CONTROL`):** Token-protected Flask UI (`SSE /api/events`, compiled offline **Tailwind CSS v4** bundle, `/classic` fallback) with live MJPEG stream + snapshots, interactive `123`-node workbench blueprint map, `4`-point camera calibration, press-and-hold joystick + safe `WASD` drive, servo sliders, click-to-target (`SELECT OBJECT` / `SELECT PLACE` / `GO`), tabbed operations dock, and latched Emergency Stop.
- **Voice & Advisory AI:** Offline speech-to-text (`faster-whisper` / `openai-whisper` / `vosk`), TTS (`piper` / `espeak-ng`), deterministic command parser, and optional Ollama (`qwen2.5:1.5b`) high-level planner.
- **Dual-Layer Safety:** `SafetyGuard` validator on the Raspberry Pi + independent firmware limits on the Arduino UNO (move timeout, `5 cm` ultrasonic obstacle floor, `3 s` comms watchdog, latched E-stop).

> See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for system design, [`docs/DOCUMENTATION.md`](docs/DOCUMENTATION.md) for setup/runbooks & full changelog, [`output/results/README.md`](output/results/README.md) for model training & benchmark archives, and [`arduino/info.md`](arduino/info.md) for UNO firmware `v2.0` & wiring details.

---

## Architecture & Perception Pipeline

| System Architecture | 3-Stage Perception & Failover Pipeline |
| :---: | :---: |
| ![System Architecture](docs/diagrams/system_architecture.png) | ![Perception Pipeline](docs/diagrams/perception_pipeline.png) |

---

## 1. Project Layout

| Path | Purpose |
|---|---|
| `run.py` | Main entry point (`--simulate`, `--autostart`, `--console`, `--display`, `--port`, `--token`, `--camera`) |
| `config.json` | Runtime configuration (speeds, motor map, arm limits/poses/IK, vision, mission, monitor, web, voice, LLM) |
| `arduino/robot/` | Arduino UNO firmware `v2.0` (`robot.ino`), HW-130 pin/protocol docs (`info.md`), and Wokwi virtual simulation (`diagram.json`, `wokwi.toml`, `wokwi_test.yaml`) |
| `arduino/info.md` | Arduino pin mapping, serial protocol reference, and flashing instructions |
| `main/` | Modular Python package: `app.py`, `core/` (`settings`, `memory`, `safety`, `registry`), `hardware/` (`arm`, `ik`, `pca9685`, `rgb_light`, `serial_link`, `sim`), `vision/` (`system`, `vial_detector`, `vial_embedder`, `printed_digits`, `seq_ocr`, `bytetrack`, `workbench`, `targeting`, `handwritten`, `digits`), `autonomy/` (`controller`, `mission`, `monitor`, `navigation`, `planner`, `commands`, `local_llm`), `interface/` (`webapp`, `speech`, `voice`) |
| `main/static/` | Offline Tailwind CSS v4 dashboard (`index.html`, `src/input.css`, compiled `assets/app.css`, `assets/app.js` + ES modules) + `classic.html` (`/classic`) |
| `output/` | `output/models/` (trained ONNX/CNN/digit/embedder/backup models, binaries gitignored), `output/results/` (tracked training curves & evaluation archive `v1`–`v7` + `backup_ssdlite320_mobilenetv3`), and `output/weigths/` (raw training weights, contents gitignored) |
| `data/` | Reference photos (`assets/workbench.jpg`, `assets/workbench-format.png`, `assets/bottle_source.jpg`), `workbench_map.json`, `dataset_real/`, and runtime logs/DB (gitignored) |
| `tools/` | `tools/data/` (`extract_workbench_map.py`, `prepare_vial_dod_dataset.py`, `build_workbench_dataset.py`, `build_vial_ood_dataset.py`, `fetch_ood_dataset.py`, `generate_dataset.py`, `make_yolo_dataset.py`), `tools/train/` (`train_yolo.py`, `train_ssdlite.py`, `build_vial_embeddings.py`, `train_printed_cnn.py`, `train_seq_ocr.py`, `train_printed_digits.py`, `train_handwritten.py`, `train_digit_model.py`), `tools/eval/` (`evaluate_vial_pipeline.py`, `evaluate_detector.py`, `test_vial_frame.py`, `archive_results.py`), `tools/hardware/` (`wiring_test.py`, `calibrate_arm.py`, `calibrate_ik.py`, `ik_pick.py`, `ros2_observer.py`) |
| `scripts/` | `scripts/setup/` (`install.sh`, `setup_pi.sh`, `setup_arduino.sh`, `setup_voice.sh`, `setup_ollama.sh`, `setup_tunnel.sh`, `setup_ui.sh`), `scripts/ops/` (`start_robot.sh`, `dev_sim.sh`, `webots_sim.sh`, `start_tunnel.sh`, `deploy_to_pi.sh`, `fef4sd-robot.service`), `scripts/dev/` (`check.sh`, `doctor.sh`, `build_ui.sh`, `train_pipeline.sh`, `webots_check.sh`) |
| `tests/` | Pytest suite (`83` unit & integration tests + `1` hardware-optional skip) |
| `docs/` | [`ARCHITECTURE.md`](docs/ARCHITECTURE.md), [`DOCUMENTATION.md`](docs/DOCUMENTATION.md) (runbook + consolidated changelog), and [`diagrams/`](docs/diagrams/system_architecture.png) |

---

## 2. Hardware & Wiring

| Subsystem | Connection |
|---|---|
| **4× Drive Motors (`M1`–`M4`)** | HW-130 V0.0.4 L293D motor shield on Arduino UNO (`D3–D8, D11, D12` used by shield) |
| **Ultrasonic (`HC-SR04`)** | `TRIG` → Arduino `A0`, `ECHO` → Arduino `A1` |
| **Battery Sense** | Arduino `A2` via resistor divider (`20 kΩ` from battery `+`, `10 kΩ` to GND = ratio `3.0`) for 2S 18650 pack (`7.4 V` nom) |
| **4-DOF Arm (`MG996R` servos)** | PCA9685 16-channel board on Pi I2C (`bus 1`, `0x40`); channels `0..3` = `base, shoulder, elbow, gripper` |
| **RGB Status Light** | Pi GPIO pins in `config.json` (`rgb`: `7, 8, 25`) |
| **Pi ↔ Arduino** | USB cable (`/dev/ttyACM0`, `115200` baud) |
| **Camera** | USB webcam on Raspberry Pi (`640×480` MJPG) |

> **CRITICAL POWER WARNING:** Always power the PCA9685 servo `V+` terminal from a dedicated **5–6 V (≥ 5 A)** UBEC/buck regulator (with a decoupling capacitor and common GND shared with the Pi and Arduino). Never power MG996R arm servos from the Raspberry Pi 5 V pin.

---

## 3. Installation

### 3.1 One-Command Automated Setup (`scripts/setup/install.sh`)
Python `>=3.11` is required. Use the unified installer to provision OS libraries, `uv` `.venv`, `.env`, and optional toolchains automatically (auto-detects Raspberry Pi 5 vs. dev workstation):

```bash
# Auto-detect platform (Raspberry Pi 5 -> pi profile; Linux/macOS -> dev profile)
./scripts/setup/install.sh

# Full Raspberry Pi 5 production setup + systemd service
./scripts/setup/install.sh --profile pi --install-service

# Dev workstation + Arduino CLI + ML training stack + Tailwind UI
./scripts/setup/install.sh --profile dev --with-arduino --with-train

# Install everything (core, hardware/dev, UI, voice, OCR, Arduino, Ollama, cloudflared)
./scripts/setup/install.sh --profile all --install-service

# Verify dependencies, models, binaries, and Pi hardware interfaces
./scripts/dev/doctor.sh
```

Individual modular installers can also be run standalone:
* **Raspberry Pi 5 bootstrap:** `./scripts/setup/setup_pi.sh [--with-voice] [--with-arduino] [--with-ollama] [--with-tunnel] [--install-service]`
* **Arduino UNO + Wokwi CLI:** `./scripts/setup/setup_arduino.sh [--with-wokwi] [--compile] [--flash [PORT]]`
* **Voice STT & Piper TTS:** `./scripts/setup/setup_voice.sh [--with-vosk] [--prefetch-whisper]`
* **Local AI Planner (Ollama):** `./scripts/setup/setup_ollama.sh [--model qwen2.5:1.5b]`
* **Cloudflare HTTPS tunnel:** `./scripts/setup/setup_tunnel.sh`
* **Tailwind CSS v4 UI toolchain:** `./scripts/setup/setup_ui.sh`

### 3.2 Manual Installation (Arduino / `uv` / `pip`)
**Arduino UNO:**
1. Run `./scripts/setup/setup_arduino.sh --flash` (or install **Adafruit Motor Shield V1** (`AFMotor.h`) in the Arduino IDE and upload `arduino/robot/robot.ino`).
2. With wheels off the ground, run `.venv/bin/python tools/hardware/wiring_test.py` to map `M1`–`M4` into `config.json` -> `motors.map`.

**Python with `uv`** (uses `pyproject.toml` and `uv.lock`):
```bash
uv sync --extra pi --dev   # omit --extra pi on macOS/PC simulation
```
Optional extras in `pyproject.toml`: `pi`, `voice`, `vosk`, `ocr`, `yolo`, `train`.

**Python with `venv` + `pip`** on Raspberry Pi OS 64-bit:
```bash
sudo raspi-config nonint do_i2c 0
sudo apt update && sudo apt install -y python3-venv i2c-tools v4l-utils espeak-ng alsa-utils libportaudio2 libopenblas-dev libgl1 libglib2.0-0 libgomp1 fonts-dejavu-core liblgpio-dev swig
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
```

### 3.3 Docker & Compose (Simulation & Raspberry Pi 5)
1. Ensure `.env` exists (`cp .env.example .env`) so `ROBOT_TOKEN` and `ROBOT_PORT` are loaded into Compose.
2. Trained `.onnx` / `.npz` / NCNN models in `output/models/` are bind-mounted read-only at runtime (no rebuild needed when updating weights):
```bash
# Local simulation dashboard (opens on http://localhost:${ROBOT_PORT:-8080})
docker compose up -d --build

# Raspberry Pi 5 physical hardware container (mounts I2C/USB/camera/GPIO)
docker compose --profile pi up -d --build

# Optional Cloudflare HTTPS tunnel sidecar
docker compose --profile tunnel up -d
```

---

## 4. Running & Calibration

### 4.1 Hardware-Free Simulation & Script Workflow
```bash
# Quick local simulation + web dashboard (or add --watch-css while editing UI)
./scripts/ops/dev_sim.sh --bottles 4 --autostart --console

# 3D Webots simulation (Webots R2027a): opens Webots, then the app + dashboard against it
./scripts/ops/webots_sim.sh                 # add --console, --pose carry, --headless

# Headless Webots self-checks (world, drive, arm pick/place, vial safety)
./scripts/dev/webots_check.sh               # --snapshot also refreshes docs/cad/webots_*.png

# Or invoke run.py directly
.venv/bin/python run.py --simulate --bottles 4 --autostart --console

# Compile Tailwind CSS v4 offline bundle
./scripts/dev/build_ui.sh

# Train Stage 1 YOLO + Stage 2 DigitCNN on Apple Silicon MPS / GPU / CPU
./scripts/dev/train_pipeline.sh

# Train Stage 1 Backup (SSDLite320), Stage 1B Embedder bank, or Stage 2 CRNN-CTC
.venv/bin/python tools/train/train_ssdlite.py --device mps --epochs 140
.venv/bin/python tools/train/build_vial_embeddings.py
.venv/bin/python tools/train/train_seq_ocr.py --device mps --epochs 45

# Raspberry Pi 5 bootstrap (first install) and code/model sync from dev machine
./scripts/setup/setup_pi.sh --install-service
./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local --restart
```

> **Model Failover & OCR Mode (`config.json` -> `vision`):** `VisionSystem` automatically fails over to `vial_detector_ssd.onnx` (`SSDLite320-MobileNetV3`) if `vial_detector.onnx` is missing or fails to load, or set `"vial_use_backup": true` to run the backup detector explicitly. Select Stage 2 OCR via `"ocr_backend": "ensemble" | "crnn" | "cnn"`.

### 4.2 Real Robot Calibration & Launch
1. **Motor wiring:** `python tools/hardware/wiring_test.py` (wheels lifted).
2. **Drive speeds:** Measure real floor speed and pivot rate into `drive.forward_cm_per_s` and `drive.turn_deg_per_s`.
3. **Arm poses:** `python tools/hardware/calibrate_arm.py` (calibrate `home`, `carry`, `pick_ready`, `pick_reach`, `place_ready`, `place_reach`).
4. **Camera / IK floor homography:** `python tools/hardware/calibrate_ik.py` (after rigidly mounting the webcam), then verify with `python tools/hardware/calibrate_ik.py --check 0 20 3`.
5. **Real handwritten labels:** Add webcam photos to `data/dataset_real/bottles/` (`*_n<number>.jpg`) and `data/dataset_real/slots/` (`labels.csv`), then run `python tools/train/train_handwritten.py --evaluate`.
6. **Launch:** `python run.py` starts in **MANUAL** mode and prints the dashboard URL and access code (`?t=<code>` or `X-Token`).

### 4.3 First-Test Checklist
1. Lift wheels off the ground; verify `STOP` and `EMERGENCY STOP` halt all motion.
2. Verify all 4 directions and jog each arm joint slowly within mechanical stops.
3. Run one manual pick & drop before switching to `AUTO`.

---

## 5. Web App, Commands & Tests

* **Access & Tunnel:** Configure `.env` (see `.env.example`) or pass `--token` / `ROBOT_TOKEN`. Expose over HTTPS with `scripts/ops/start_tunnel.sh` (`cloudflared`).
* **Boot service & launcher:** `scripts/ops/fef4sd-robot.service` invokes `scripts/ops/start_robot.sh` (with `.env` support and hardware/model preflight checks); install automatically on the Pi with `./scripts/setup/setup_pi.sh --install-service`.
* **Click-to-target:** On the dashboard, click **SELECT OBJECT** → click bottle/object → **SELECT PLACE** → click slot or floor → **GO**.
* **Voice / Text commands (`main/autonomy/commands.py`):** `start`, `pause`, `resume`, `stop`, `emergency stop`, `auto`, `manual`, `turn left/right`, `go forward 30 centimeters`, `go back`, `pick bottle <N>`, `drop on platform <N>`, `open/close gripper`, `arm up/down/home`, `scan`, `status`, `return home`.
* **Automated checks & tests:**
  ```bash
  ./scripts/dev/check.sh
  ```

---

## 6. Current Limitations & Upgrade Roadmap

- Autonomous mission accuracy, 3-stage ONNX perception (with `MobileNetV2` embedding gate, `CRNN-CTC` + `DigitCNN` OCR, and `SSDLite320` failover), closed-loop `ArmIK`, and dashboard SSE controls have been verified in simulation and local unit/integration tests (`83` passing tests + `1` hardware-optional skip); full physical chassis & hardware calibration on the target workbench is pending.
- Ultrasonic-only obstacle sensing (`HC-SR04`) can miss thin/clear glass vials at oblique angles and has no side/rear coverage.
- See [`docs/DOCUMENTATION.md`](docs/DOCUMENTATION.md) for runbooks and [`output/results/README.md`](output/results/README.md) for the complete versioned model archive.
