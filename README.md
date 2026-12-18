# FEF-AI 4SD Chemical Test-Bottle Sorting Robot

An autonomous mobile manipulator that finds small numbered glass chemical test bottles, picks each one up with a 4-DOF servo arm, and places it on the designated spot with the matching number.

**Core Capabilities**
- **3-Stage Vision & Tracking:** `YOLO11n@640` (`v7_yolo11n_640_vial_dod_refined` `Vial` vs `DOD` distractor rejection in OpenCV DNN ONNX + `vial_detector.json`, with automatic `SSDLite320-MobileNetV3` ONNX backup failover `vial_detector_ssd.onnx` / `vial_use_backup`), `MobileNetV2` embedding verifier, ByteTrack persistent IDs, upgraded `3-layer DigitCNN` + `CRNN-CTC` ensemble OCR (`printed_digits.onnx` + `label_crnn.onnx`, all 123 workbench labels) + handwritten digit fallback (`hand_digits.npz`), 123-node `WorkbenchOverlay` planar homography projection (`data/workbench_map.json`), and click-to-target tracking (`GrabCut` + `CSRT`).
- **Autonomous Mission & Navigation:** `SEARCH → DETECT → TRACK → APPROACH → ALIGN → PICK → TRANSPORT → DROP → VERIFY`, with ultrasonic occupancy grid + A* obstacle avoidance, closed-loop `ArmIK` (`4-DOF` proportional interpolation), dual-camera switching (`front` / `wrist`), execution anomaly monitor, and `RETURN_HOME`.
- **Live Dashboard (`FEF-AI4SD BOT CONTROL`):** Token-protected Flask UI (`SSE /api/events`, compiled offline **Tailwind CSS v4** bundle, `/classic` fallback) with live MJPEG stream + snapshots, interactive `123`-node workbench blueprint map, `4`-point camera calibration, press-and-hold joystick + safe `WASD` drive, servo sliders, click-to-target (`SELECT OBJECT` / `SELECT PLACE` / `GO`), tabbed operations dock, and latched Emergency Stop.
- **Voice & Advisory AI:** Offline speech-to-text (`faster-whisper` / `openai-whisper` / `vosk`), TTS (`piper` / `espeak-ng`), deterministic command parser, and optional Ollama (`qwen2.5:1.5b`) high-level planner.
- **Dual-Layer Safety:** `SafetyGuard` validator on the Raspberry Pi + independent firmware limits on the Arduino UNO (move timeout, `5 cm` ultrasonic obstacle floor, `3 s` comms watchdog, latched E-stop).

> See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for system design, [`docs/DOCUMENTATION.md`](docs/DOCUMENTATION.md) for setup/runbooks & full changelog, [`docs/vision_model_plan.md`](docs/vision_model_plan.md) for Raspberry Pi 5 vision architecture, and [`docs/scratchpad.md`](docs/scratchpad.md) for the hardware/calibration checklist.

---

## 1. Project Layout

| Path | Purpose |
|---|---|
| `run.py` | Main entry point (`--simulate`, `--autostart`, `--console`, `--display`, `--port`, `--token`, `--camera`) |
| `config.json` | Runtime configuration (speeds, motor map, arm limits/poses/IK, vision, mission, monitor, web, voice, LLM) |
| `arduino/robot/` | Arduino UNO firmware `v2.0` (`robot.ino`), HW-130 pin/protocol docs (`info.md`), and Wokwi virtual simulation (`diagram.json`, `wokwi.toml`, `wokwi_test.yaml`) |
| `arduino/info.md` | Arduino pin mapping, serial protocol reference, and flashing instructions |
| `main/` | Modular Python package: `app.py`, `core/` (`settings`, `memory`, `safety`, `registry`), `hardware/` (`arm`, `ik`, `pca9685`, `rgb_light`, `serial_link`, `sim`), `vision/` (`system`, `vial_detector`, `printed_digits`, `bytetrack`, `workbench`, `targeting`, `handwritten`, `digits`), `autonomy/` (`controller`, `mission`, `monitor`, `navigation`, `planner`, `commands`, `local_llm`), `interface/` (`webapp`, `speech`, `voice`) |
| `main/static/` | Offline Tailwind CSS v4 dashboard (`index.html`, `src/input.css`, compiled `assets/app.css`, `assets/app.js` + ES modules) + `classic.html` (`/classic`) |
| `output/` | `output/models/` (trained ONNX/CNN/digit models, binaries gitignored), `output/results/` (tracked training curves & evaluation archive `v1`–`v7`), and `output/weigths/` (raw training weights, contents gitignored) |
| `data/` | Reference photos (`assets/workbench.jpg`, `assets/workbench-format.png`, `assets/bottle_source.jpg`), `workbench_map.json`, `dataset_real/`, and runtime logs/DB (gitignored) |
| `tools/` | `tools/data/` (`extract_workbench_map.py`, `prepare_vial_dod_dataset.py`, `build_workbench_dataset.py`, `build_vial_ood_dataset.py`, `fetch_ood_dataset.py`, `generate_dataset.py`, `make_yolo_dataset.py`), `tools/train/` (`train_yolo.py`, `train_ssdlite.py`, `build_vial_embeddings.py`, `train_printed_cnn.py`, `train_seq_ocr.py`, `train_printed_digits.py`, `train_handwritten.py`, `train_digit_model.py`), `tools/eval/` (`evaluate_vial_pipeline.py`, `evaluate_detector.py`, `test_vial_frame.py`, `archive_results.py`), `tools/hardware/` (`wiring_test.py`, `calibrate_arm.py`, `calibrate_ik.py`, `ik_pick.py`, `ros2_observer.py`) |
| `scripts/` | `scripts/setup/` (`install.sh`, `setup_pi.sh`, `setup_arduino.sh`, `setup_voice.sh`, `setup_ollama.sh`, `setup_tunnel.sh`, `setup_ui.sh`), `scripts/ops/` (`start_robot.sh`, `dev_sim.sh`, `start_tunnel.sh`, `deploy_to_pi.sh`, `fef4sd-robot.service`), `scripts/dev/` (`check.sh`, `doctor.sh`, `build_ui.sh`, `train_pipeline.sh`) |
| `tests/` | Pytest suite (`80` unit & integration tests + 1 hardware-optional skip) |
| `docs/` | `ARCHITECTURE.md`, `DOCUMENTATION.md` (runbook + consolidated changelog), `vision_model_plan.md`, and `scratchpad.md` |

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

# Or invoke run.py directly
.venv/bin/python run.py --simulate --bottles 4 --autostart --console

# Compile Tailwind CSS v4 offline bundle
./scripts/dev/build_ui.sh

# Train Stage 1 YOLO + Stage 2 DigitCNN on Apple Silicon MPS / GPU / CPU
./scripts/dev/train_pipeline.sh

# Raspberry Pi 5 bootstrap (first install) and code/model sync from dev machine
./scripts/setup/setup_pi.sh --install-service
./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local --restart
```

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
* **Voice / Text commands (`main/commands.py`):** `start`, `pause`, `resume`, `stop`, `emergency stop`, `auto`, `manual`, `turn left/right`, `go forward 30 centimeters`, `go back`, `pick bottle <N>`, `drop on platform <N>`, `open/close gripper`, `arm up/down/home`, `scan`, `status`, `return home`.
* **Automated checks & tests:**
  ```bash
  ./scripts/dev/check.sh
  ```

---

## 6. Current Limitations & Upgrade Roadmap

- Autonomous mission accuracy, 3-stage ONNX perception, closed-loop `ArmIK`, and dashboard SSE controls have been verified in simulation and local unit/integration tests (`78` automated tests + offline workbench composite evaluation); full physical chassis & hardware calibration on the target workbench is pending.
- Ultrasonic-only obstacle sensing (`HC-SR04`) can miss thin/clear glass vials at oblique angles and has no side/rear coverage.
- See [`docs/scratchpad.md`](docs/scratchpad.md) for the complete electrical, firmware, IK, vision, and code-structure upgrade checklist.
