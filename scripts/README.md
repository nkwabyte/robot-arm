# Scripts

Helper scripts for setting up, running, checking and deploying the FEF-AI 4SD robot.
Run them from the repository root, for example `./scripts/ops/webots_sim.sh`. Every script takes `-h` / `--help`
and prints its full list of options.

| Folder | What it's for |
|---|---|
| [`setup/`](#setup-install-once) | Install things once: Python environment, Raspberry Pi, Arduino, cameras, voice, UI, tunnel |
| [`ops/`](#ops-run-the-robot) | Run the robot: real hardware, the 2D simulator, the Webots 3D simulator, the tunnel, deploy to the Pi |
| [`dev/`](#dev-check-build-train) | Check, build and train: tests, diagnostics, CSS bundle, ML pipeline, Webots checks |

## Quick start

| I want to… | Run |
|---|---|
| Set up a new laptop | `./scripts/setup/install.sh` |
| Set up the Raspberry Pi | `./scripts/setup/setup_pi.sh --install-service` |
| Try the robot without hardware (2D) | `./scripts/ops/dev_sim.sh --bottles 4 --autostart --console` |
| Run the 3D simulation in Webots | `./scripts/ops/webots_sim.sh --console` |
| Run the real robot | `./scripts/ops/start_robot.sh` |
| Check everything still works | `./scripts/dev/check.sh` (and `./scripts/dev/webots_check.sh` for the 3D sim) |
| Push the code to the Pi | `./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local --restart` |

## Settings shared by the scripts (`.env`)

The run scripts read `.env` in the repository root if it exists. Copy `.env.example` to start one
(`setup_pi.sh` and `install.sh` create it with a random token).

| Variable | Used for | Default |
|---|---|---|
| `ROBOT_TOKEN` | Access code for the web dashboard (`http://localhost:8080/?t=<token>`). Keep it private | `dev` in the simulators; random on the robot |
| `ROBOT_PORT` | Web dashboard port | `8080` |
| `OMP_NUM_THREADS`, `OPENBLAS_NUM_THREADS` | Thread caps for the Pi 5 (set by `start_robot.sh`) | — |

---

## `setup/`: install once

| Script | What it does |
|---|---|
| `install.sh` | The main installer for Raspberry Pi 5, Linux or macOS: system packages, the Python `.venv`, `.env`, and optional extras. Picks a profile automatically (`pi` on a Pi, `dev` otherwise) |
| `setup_pi.sh` | First-time Raspberry Pi 5 setup (same as `install.sh --profile pi`): OS packages, I2C, user groups, `.venv`, `.env`, and with `--install-service` the boot service |
| `setup_arduino.sh` | `arduino-cli`, the UNO board core and the motor-shield library; `--compile` builds and `--flash [PORT]` uploads `arduino/robot/robot.ino` |
| `setup_cameras.sh` | Gives the cameras fixed names (`/dev/cam-front`, `/dev/cam-wrist`) by USB port, because both ESP32-S3-CAM boards look identical. Run on the Pi with the cameras plugged in |
| `setup_voice.sh` | Offline speech: faster-whisper (speech to text), Piper + espeak-ng (text to speech) |
| `setup_ollama.sh` | Ollama and the local planner model from `config.json` |
| `setup_ui.sh` | Node + Tailwind CSS and a first build of the dashboard stylesheet |
| `setup_tunnel.sh` | `cloudflared`, for reaching the dashboard over HTTPS (`ops/start_tunnel.sh`) |

```bash
./scripts/setup/install.sh                                  # auto: Pi or laptop
./scripts/setup/install.sh --profile dev --with-arduino     # laptop: simulators, UI, Arduino tools
./scripts/setup/install.sh --profile pi --install-service   # full Raspberry Pi 5 setup
./scripts/setup/install.sh --dry-run                        # show what it would do, change nothing
```

`--profile` options: `auto` (default), `pi`, `dev`, `train` (adds the ML training stack), `all`.
Extras combine with any profile: `--with-ui`, `--with-voice`, `--with-arduino`, `--with-ollama`, `--with-tunnel`,
`--with-train` and more (see `--help`).

**Cameras on the Pi** (after plugging them into the USB ports from `docs/HARDWARE_BUILD.md` §10.2):

```bash
./scripts/setup/setup_cameras.sh --list     # show each camera and its USB port
./scripts/setup/setup_cameras.sh            # asks which camera is front / wrist and installs the udev rules
```

Then set `cameras.front.source` to `/dev/cam-front` and `cameras.wrist.source` to `/dev/cam-wrist` in `config.json`.

**Arduino firmware:**

```bash
./scripts/setup/setup_arduino.sh --flash                    # compile and upload; finds the port itself
./scripts/setup/setup_arduino.sh --flash /dev/ttyACM0       # or name the port
```

---

## `ops/`: run the robot

### `webots_sim.sh`: 3D simulation in Webots

Opens the workbench and the robot in Webots, waits until the simulated robot is ready, then starts the normal app
against it. The app uses the same code as on the real robot; only the connection to the hardware changes
(see `docs/SIMULATION.md`).

**Needs:** Webots R2027a in `/Applications/Webots.app` (or set `WEBOTS=/path/to/webots`) and the `.venv`.

```bash
./scripts/ops/webots_sim.sh                      # Webots window + app; dashboard at http://localhost:8080/?t=<token>
./scripts/ops/webots_sim.sh --console            # also type commands here: "turn left", "forward", "pick bottle 2"
./scripts/ops/webots_sim.sh --pose carry         # start with the arm in a named pose
./scripts/ops/webots_sim.sh --pose 90,20,90,60   # ... or base,shoulder,elbow,gripper in degrees
./scripts/ops/webots_sim.sh --autostart          # start the mission straight away
./scripts/ops/webots_sim.sh --headless           # no window (cameras still work)
./scripts/ops/webots_sim.sh --webots-only        # only Webots; start the app yourself: .venv/bin/python run.py --webots
./scripts/ops/webots_sim.sh -- --duration 60     # anything after -- goes to run.py
```

| Option | Meaning |
|---|---|
| `--headless` | Run Webots without a window |
| `--pose NAME` or `--pose b,s,e,g` | Arm pose at start: `home` (default), `carry`, `pick_ready`, `pick_reach`, `place_ready`, `place_reach`, or four servo angles |
| `--webots-only` | Start only Webots |
| `--port`, `--token` | Dashboard port and access code (default: from `.env`, else `8080` / `dev`) |
| `--autostart` | Switch to AUTO and start the mission |
| `--console` | Accept typed commands in the terminal |

- **Stopping:** close the Webots window or press Ctrl-C; the script stops both Webots and the app.
- **Only one at a time:** if another simulation is already running, the script stops with a message; close the
  other one first.
- **Webots log:** `/tmp/fef_webots.log` (look here if Webots doesn't start).
- **First run on macOS:** Webots may need its Gatekeeper exception (`docs/HARDWARE_BUILD.md` D24).

### `dev_sim.sh`: 2D simulator (no Webots, no hardware)

A fast, flat simulated arena with bottles, running the same app. Good for working on the dashboard and the mission
logic.

```bash
./scripts/ops/dev_sim.sh                                   # 4 bottles, 25x speed
./scripts/ops/dev_sim.sh --bottles 6 --autostart --console
./scripts/ops/dev_sim.sh --watch-css                       # also rebuild the CSS while editing the UI
```

Options: `--port`, `--token`, `--bottles N`, `--speed FACTOR`, `--autostart`, `--console`, `--watch-css`.

### `start_robot.sh`: the real robot

Launches the app on the Raspberry Pi with the real camera, Arduino and arm. It loads `.env`, applies the Pi 5
thread limits and runs quick hardware and model checks first (warnings only). Extra options go to `run.py`.

```bash
./scripts/ops/start_robot.sh
./scripts/ops/start_robot.sh --port 8080 --console
```

**At boot:** `fef4sd-robot.service` runs this script as the `pi` user from `/home/pi/robot-arm`. Install it with
`./scripts/setup/setup_pi.sh --install-service`, then:

```bash
sudo systemctl status fef4sd-robot        # is it running?
sudo systemctl restart fef4sd-robot       # restart after a change
journalctl -u fef4sd-robot -f             # follow its log
```

### `deploy_to_pi.sh`: copy the code to the Pi

Copies the code, the compiled dashboard CSS, the workbench map and the exported models with `rsync`. It leaves out
`.venv`, `.env`, datasets and training checkpoints.

```bash
./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local                     # to /home/pi/robot-arm
./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local --restart           # and restart the service
./scripts/ops/deploy_to_pi.sh pi@raspberrypi.local --dry-run           # show what would be copied
```

### `start_tunnel.sh`: reach the dashboard from anywhere

Opens a temporary public HTTPS address (`https://<random>.trycloudflare.com`) to the dashboard. Needs `cloudflared`
(`setup/setup_tunnel.sh`). Anyone with the address **and** the access code can control the robot, so share both
carefully and stop the tunnel (Ctrl-C) when you're done.

```bash
./scripts/ops/start_tunnel.sh            # port from ROBOT_PORT, else 8080
./scripts/ops/start_tunnel.sh 8090
```

---

## `dev/`: check, build, train

| Script | What it does |
|---|---|
| `check.sh` | Quick health check: script syntax and permissions, dashboard CSS present, unit tests. Run before committing |
| `webots_check.sh` | All Webots checks without a window, with a PASS/FAIL summary (a few minutes) |
| `doctor.sh` | Looks at the whole setup: Python packages, system tools, config, models, and on the Pi the I2C, serial and camera devices |
| `build_ui.sh` | Builds the dashboard stylesheet `main/static/assets/app.css`; `--watch` rebuilds on every change |
| `train_pipeline.sh` | Trains and evaluates the vision models (vial detector and digit reader) |

```bash
./scripts/dev/check.sh
./scripts/dev/webots_check.sh                 # world, drive, turns, cameras, edge stop, pick and place, vial safety
./scripts/dev/webots_check.sh --snapshot      # also refresh docs/cad/webots_workbench.png and webots_robot.png
./scripts/dev/doctor.sh                       # --strict: fail on any missing core item
./scripts/dev/build_ui.sh --watch
./scripts/dev/train_pipeline.sh --device mps --epochs 220
```

**`webots_check.sh`** runs these, each must report ALL OK:

| Check | What it tests |
|---|---|
| `world_check` (2 parts) | The vials settle on the desk; vials dropped on the raised plate stand up |
| `robot_check` | The robot drives straight and turns in place |
| `webots_bridge_test` | The app's own drivers against the simulation: drive distance, turn rate, cameras, table-edge stop |
| `webots_arm_test` | Pick a vial, carry it, place it on the plate |
| `webots_guard_test` | Vial keep-out while driving and the wrist-camera grasp check |

The full output goes to `/tmp/fef_webots_check.log`. Close any running Webots simulation first.

**`train_pipeline.sh`** options: `--device mps|cpu|0`, `--epochs N` (detector, default 220), `--cnn-epochs N`
(digit reader, default 35), and `--skip-dataset`, `--skip-yolo`, `--skip-cnn`, `--skip-eval` to run only part of it.
It needs the training extras: `./scripts/setup/install.sh --profile train`.

---

## Adding a script

- Put it in the folder that fits (`setup/`, `ops/` or `dev/`), start it with `#!/usr/bin/env bash` and
  `set -euo pipefail`, and give it a `-h` / `--help`.
- Make it executable (`chmod +x`); `dev/check.sh` fails on a script that isn't.
- Add it to this file.
