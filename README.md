# FEF-AI 4SD Numbered-Bottle Sorting Robot

A robot that finds bottles labelled **1-20**, picks each one up and places it on the platform slot with the **same number**, until every bottle is done. It follows `FEF-AI_robotdoc.docx`.

**Features**
- Camera vision: detects the bottle and reads its number (classical OpenCV + trained digit reader, optional YOLO)
- Autonomous mission: search, approach, pick, find the matching slot, place, repeat
- Web control app (phone or PC): AUTO / MANUAL switch, live camera, battery %, ultrasonic distance and radar, press-and-hold manual driving, arm buttons, emergency stop
- Voice commands (offline, Vosk) and typed commands, using the same parser
- RGB status light, 4-DOF arm on a PCA9685, SQLite memory of what was done
- Safety validator between every decision-maker (vision, voice, web, optional local LLM) and the hardware

```
camera -> vision (bottle + number) --\
voice (Vosk, offline) ---------------+-> mission / command parser -> SAFETY GUARD -> controller -> Arduino UNO (motors, ultrasonic, battery)
web app (phone, via tunnel) ---------/                                                          -> PCA9685 (arm servos)
```
Limits are enforced twice: in `main/safety.py` on the Raspberry Pi, and again in the Arduino firmware (obstacle stop, maximum move time, communication watchdog, latched emergency stop).

---

## 0. Version 4 (8 Dec 2026) - start here
New dashboard **FEF-AI4SD BOT CONTROL**, ByteTrack IDs with read-once numbers, object registry, spec mission
states (SEARCH ... VERIFY), A* obstacle avoidance and return home, AI planner (Ollama Qwen2.5, high-level only),
Whisper/Piper voice. **docs/ARCHITECTURE.md** explains the architecture, deployment, testing and future work;
docs/CHANGES.md lists every change. Quick try without hardware: `python run.py --simulate --autostart --bottles 3`.

## 0b. Click-to-target (11 Dec 2026)
Pick and place any object by clicking it in the dashboard's camera view:
1. **SELECT OBJECT**, then click the object in the picture. A detected bottle label is followed by its
   ByteTrack ID (and its number, once read); anything else is cut out around the click and followed by
   OpenCV's CSRT tracker.
2. **SELECT PLACE**, then click a **slot card** or a **spot on the floor**. Skip this step to have the robot put
   the object down in front of itself. Floor clicks need the camera calibration (`tools/calibrate_ik.py`).
3. **GO**. The robot runs TRACK -> APPROACH -> ALIGN -> PICK -> TRANSPORT -> DROP and returns to idle; the
   target (amber) and the destination (cyan) are drawn on the video and the floor map.
Every movement still passes the safety guard, and E-STOP / STOP work as always. After a turn the target is
found again from the direction it was last seen; very small, distant objects are hard to track, so drive
closer first if the dashboard warns about it. Code: `main/targeting.py`, `Mission.start_click()`.

## 1. Project layout
| Path | Purpose |
|---|---|
| `run.py` | Main program (real robot or `--simulate`) |
| `config.json` | All settings (speeds, arm poses, pins, mission, web) |
| `arduino/fef4sd_robot/fef4sd_robot.ino` | Arduino UNO firmware |
| `main/` | Python package: vision, mission, controller, safety, arm, web app, voice, memory, simulator |
| `main/static/index.html` | Web control page |
| `models/digit_knn.npz` | Trained digit reader |
| `tools/` | `calibrate_arm.py`, `calibrate_ik.py`, `wiring_test.py`, `ik_pick.py`, `ros2_observer.py`, dataset generation, training, and evaluation scripts |
| `scripts/` | `start_tunnel.sh` (public link), `fef4sd-robot.service` (start on boot) |
| `tests/` | Automated tests |
| `data/` | All static and runtime data: `data/assets/bottle_source.jpg`, `data/dataset_real/` (`bottles/` & `slots/`), plus runtime logs, SQLite DB, and calibrations |
| `docs/` | `docs/ARCHITECTURE.md` and `docs/CHANGES.md` |

## 2. Hardware and wiring
| Item | Connection |
|---|---|
| DC motors M1, M2 (left) and M3, M4 (right) | L293D motor shield on the Arduino UNO |
| Ultrasonic TRIG / ECHO | Arduino A0 / A1 (the shield uses D3-D8, D11, D12) |
| Battery sense | Arduino A2 through a divider (20k from battery +, 10k to GND = ratio 3.0), 2S pack |
| PCA9685 servo board | Raspberry Pi I2C (SDA/SCL), address 0x40; channels 0-3 = base, shoulder, elbow, gripper |
| RGB status light | Raspberry Pi GPIO, pins set in `config.json` (`rgb`) |
| Arduino to Pi | USB cable (115200 baud) |
| Webcam | USB on the Pi |

Assumptions to verify against your own hardware: the document's pin numbers for the PCA9685 were read as physical board pin numbers; the RGB green/blue pins (7, 8, 25) are guesses; battery divider ratio 3.0.
**Power the servos from their own 5-6 V supply** (not from the Pi or Arduino) and join all grounds.

## 3. Installing the code
### 3.1 Arduino UNO
1. Install the Arduino IDE on a PC; plug in the UNO by USB.
2. Sketch > Include Library > Manage Libraries, install **Adafruit Motor Shield V1**.
3. Open `arduino/fef4sd_robot/fef4sd_robot.ino`, choose Board "Arduino Uno" and the right Port, click **Upload**.
4. Connect the Arduino to the Raspberry Pi by USB.
5. **Wiring test (do this once, and again after any motor re-wiring).** Lift the robot so the wheels are off the
   ground and run `python tools/wiring_test.py` on the Pi (with `run.py` stopped). It spins each motor alone,
   asks which wheel turned and which way, then saves the real wiring in `config.json` -> `"motors": {"map": [...]}`.
   Each entry is M1..M4: `L`/`R` = side, a trailing `-` = that motor runs backwards. No re-flashing needed:
   the Pi sends this map to the Arduino at every start.

### 3.2 Raspberry Pi
Raspberry Pi OS 64-bit, on your Wi-Fi.
```bash
unzip FEF4SD_Robot.zip && cd FEF4SD_Robot
sudo apt install python3-opencv python3-numpy tesseract-ocr
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
pip install -r requirements.txt
sudo raspi-config        # Interface Options > I2C > Enable, then reboot
```
Optional extras: `pip install vosk sounddevice` (voice), `pip install ultralytics` (YOLO), `pip install pillow scipy` (simulator and dataset generator).

## 4. Running
### 4.1 Try it without hardware (simulation)
```bash
python run.py --simulate --bottles 4 --autostart --console
```
The simulator draws camera frames using the same bottle sprites as the dataset, so the real vision, mission and safety code runs unchanged.

### 4.2 Real robot
1. Measure your bottle height and the platform card width. Put them in `config.json` (`vision.bottle_height_cm`, `vision.marker_width_cm`) together with the slot spacing (`mission.slot_pitch_cm`).
2. Time a drive to set `drive.forward_cm_per_s` and `drive.turn_deg_per_s`.
3. Calibrate the arm with the wheels lifted: `python tools/calibrate_arm.py`. Save the poses `home carry pick_ready pick_reach place_ready place_reach`.
4. `python run.py` starts in **MANUAL** mode and prints a link and an **access code**. Open it from a phone on the same Wi-Fi.

Useful options: `--console` (type commands), `--display` (local camera window), `--port`, `--token`, `--camera <index|file|images:folder>`.

### 4.3 First-test checklist
1. Wheels off the ground.
2. Press STOP and EMERGENCY STOP; confirm the motors halt.
3. Test each direction button and each arm joint slowly.
4. Pick and place one bottle in MANUAL ("pick bottle 5", "drop on platform 5").
5. Only then switch to AUTO.

## 5. Web app and online link
- The page needs the access code (`?t=<code>` in the link, or the `X-Token` header). Set your own with `--token` or the `FEF4SD_TOKEN` environment variable.
- Manual driving is press-and-hold: the robot stops when you release. It only works in MANUAL mode.
- **EMERGENCY STOP** works in every mode and stays latched until cleared from the web page or keyboard (never by voice).
- Free public HTTPS link: install `cloudflared`, run `python run.py`, then in a second terminal `scripts/start_tunnel.sh`. Open the printed `https://...trycloudflare.com/?t=<access code>`. Treat link plus code like a password and stop the tunnel when finished.
- Start on boot: copy `scripts/fef4sd-robot.service` to `/etc/systemd/system/` (edit the token and paths first), then `sudo systemctl enable --now fef4sd-robot`.

## 6. Commands (voice, typed or web box)
`start`, `pause`, `resume`, `stop`, `emergency stop`, `auto`, `manual`, `turn left`, `turn right`, `go forward 30 centimeters`, `go back`, `pick bottle 5`, `drop on platform 5`, `open gripper`, `close gripper`, `arm up`, `arm down`, `arm home`, `scan`, `status`.

Voice: download a small English Vosk model into `models/` (folder name starting `vosk-model-small-en-us`). The optional local LLM (Ollama) is advisory only; its output passes through the same safety guard.

## 7. Bottle dataset, training and evaluation
`bottle_dataset_1_20/` contains 700 synthetic frames (480 train, 120 val, 100 test) plus 40 platform frames, made from your photo: the original digits are removed and numbers 1-20 are redrawn on the label, with random position, scale, rotation, backgrounds, shadows, blur, noise and lighting. Files: `images/`, YOLO `labels/` (class = number - 1), `data.yaml`, `annotations.csv`, `dataset_summary.json`.
```bash
python tools/generate_dataset.py --out ../bottle_dataset_1_20 --train 480 --val 120 --test 100   # regenerate / extend
python tools/train_digit_model.py                                                                  # retrain the digit reader
python tools/evaluate_detector.py --dataset ../bottle_dataset_1_20 --split test                    # metrics
python tools/train_yolo.py --data ../bottle_dataset_1_20/data.yaml                                 # optional YOLO (best on a PC with GPU)
```
If `models/bottle_yolo.pt` exists and `ultralytics` is installed, YOLO is used automatically alongside the classical detector.

## 8. Tests
```bash
python -m pytest -q tests
```

## 8b. Real bottles: train the handwritten-number reader
Put photos in `data/dataset_real/bottles/` (file name ends `_n<number>`, e.g. `IMG_1483_n1.jpg`) and
`data/dataset_real/slots/` (numbers in `labels.csv`), then run `python tools/train_handwritten.py --evaluate`.
Photos from the robot's own webcam at the distances it really works at help the most.

## 9. Troubleshooting
| Problem | Check |
|---|---|
| "Arduino not found" | USB cable, upload succeeded, `serial.port` in `config.json` (e.g. `/dev/ttyACM0`) |
| Arm does nothing / "PCA9685 not available" | I2C enabled, wiring, servo power, address 0x40 (`i2cdetect -y 1`) |
| Forward goes backward / left-right do not turn | Run `python tools/wiring_test.py` (firmware 1.1 needed) |
| Robot turns too far or not far enough | `drive.turn_deg_per_s` |
| "open gripper" closes it | Swap `arm.gripper_open` and `arm.gripper_closed` (and the gripper angle, 4th value, of each pose) |
| Bottle labels shown as "slot" | Print the slot cards on yellow paper and set `vision.slot_card_hsv` (see `config.json` notes in `main/settings.py`); check with `--display` |
| Numbers misread | Better lighting, matt light floor, retrain with real photos |
| Web page says invalid access code | Use the exact code printed by `run.py` |
| Robot stops by itself | Obstacle limit, low battery, or lost USB link (all intentional safety stops) |

## 10. Limitations (please read)
- **Everything was tested only on synthetic data and in the simulator.** Real camera, lighting, glare, servos, motors and grasping are untested.
- On the synthetic test split: bottles detected 89%; number correct in a single frame 57% (79% when near); platform cards 96% detected, 100% correct. The mission votes over several frames and approaches closer to read numbers, but expect to retrain with real photos.
- Simulated missions (4 bottles, 3 layouts) placed 3, 3 and 2 bottles on the correct slot, never on a wrong one. Misses were bottles the search never saw and a slot at the far edge of the platform. A missed bottle can be handled in MANUAL mode.
- Dark caps on dark floors are the weakest case; use a light, matt floor.
- The Arduino firmware was only syntax-checked on a PC. Vosk, YOLO, pyserial, smbus2 and gpiozero code paths were not executed here.
- Ultrasonic distance is the only obstacle sensor; thin or soft objects may be missed.
