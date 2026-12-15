# FEF-AI4SD BOT — architecture, deployment, testing (v4, 8 December 2026)

Order follows the master engineering prompt: **1 architecture → 2 code → 3 deployment → 4 testing → 5 future work.**

Choices agreed for this version: upgrade the existing tested code (not a rewrite); numbers are read by **our own
handwritten-digit reader only** (no EasyOCR); the **ink detector** finds labels now, with a **YOLOv8n plug-in**
and a dataset tool ready for later; **no ArUco** — floor positions come from dead reckoning + camera bearing +
ultrasonic.

---------------------------------------------------------------------------------------------------------------

## 1. Architecture

```
                 ┌─────────── Raspberry Pi 5 (Python 3.11) ─────────────────────────────────────────────┐
 USB camera ───► │ VisionWorker ─► ink detector / YOLOv8n ─► ByteTrack (IDs) ─► digit reader (new IDs only) │
                 │        │                                                     │                       │
                 │        └──── observation (bottles, slots, IDs, numbers, bearing, range) ──┐            │
                 │                                                                         ▼            │
 Mic ──Whisper─► │ voice / web / AI planner ──► command parser ──► SafetyGuard ◄── Mission state machine  │
 Speaker ◄Piper─ │        ▲                         (validator)        │         ▲   (SEARCH … VERIFY)    │
                 │        │                                            ▼         │                         │
 Phone/PC ◄────► │ Dashboard (Flask)              RobotController ──► Navigator (pose, grid, A*)          │
                 │  FEF-AI4SD BOT CONTROL           │        │             ObjectRegistry (SQLite)        │
                 └──────────────────────────────────┼────────┼─────────────────────────────────────────────┘
                                         I2C        │        │ USB serial 115200 (DRV/STOP/ESTOP/LIM/MAP…)
                                     PCA9685 ◄──────┘        ▼
                              ch0 base, ch1 shoulder,   Arduino UNO + L293D: 4 wheels, ultrasonic,
                              ch2 elbow, ch3 gripper    battery ADC, obstacle stop, 3 s watchdog, e-stop latch
```

**One rule holds everything together: nothing moves unless the SafetyGuard approved it, and only the
RobotController talks to hardware.** Voice, the dashboard, the mission and the AI planner all produce *requests*.

| Layer | Module | What it does |
|---|---|---|
| Firmware | `arduino/fef4sd_robot/` | Wheel pulses with a time cap, obstacle stop (never below 5 cm), comms watchdog (3 s), latched e-stop, per-motor wiring map. Works even if the Pi crashes. |
| Vision | `vision.py`, `handwritten.py`, `bytetrack.py` | Ink colour decides the kind (black pen on white label = bottle, red marker = slot). ByteTrack (Kalman + two-stage IoU matching) gives each object a persistent **track ID**. The number reader runs only while a track's number is unconfirmed (3 agreeing reads), then a check read every 10 frames (every 2 for slot cards, which sit side by side). Optional `YoloCandidates` replaces the ink detector's boxes. |
| Registry | `registry.py` | Track ID, number, world X/Y, target, confidence, last seen, status (`seen → target → picked → delivered → verified / failed`). In memory for the dashboard, saved to SQLite table `objects`. |
| Navigation | `navigation.py` | Dead-reckoned pose (from executed pulses; obstacle stops measured with the ultrasonic), 5 cm occupancy grid from every ultrasonic reading, **A\*** with an 18 cm safety margin (soft near start/goal so the robot can leave a margin it stopped in). |
| Mission | `mission.py` | `IDLE → SEARCH → DETECT → TRACK → APPROACH → ALIGN → PICK → TRANSPORT → DROP → VERIFY → … → COMPLETE`, plus `RETURN_HOME`, `PAUSED`, `FAILED`. |
| Safety | `safety.py`, `controller.py`, firmware | See the table below. |
| Execution monitor | `monitor.py` | Notices stuck wheels, lost targets, number conflicts, platform contact and missed grasps; tells the mission how to recover; logs each anomaly to the `events` table. |
| AI planner | `planner.py` | Ollama + Qwen2.5 returns JSON with ≤4 **high-level** actions (start/pause/resume/stop mission, pick object N, return home, set mode, status, wait). Whitelist + argument check, then each step is a controller request with source `ai`, which the SafetyGuard restricts further. Rule-based fallback when Ollama is off. |
| Voice | `speech.py` | Whisper (faster-whisper `tiny.en`, int8) → Vosk fallback; Piper → espeak-ng → text-only. Spoken events: *Mission started, Object found, Object delivered, Mission complete, Waiting for command, Obstacle detected* (+ e-stop, low battery, returning home), rate-limited. |
| Dashboard | `webapp.py`, `static/index.html` | Dark industrial UI: live camera, floor map, joystick, servo sliders, mission pipeline + controls, object table, robot status + radar, voice console, AI planner console, activity log. Access code on every request. `/classic` keeps the old page. |

### Mission states

| State | Exit when |
|---|---|
| SEARCH | a confirmed wanted bottle → TRACK; an unread candidate → DETECT; 6 full sweeps (with relocation toward open space between them) → COMPLETE |
| DETECT | its number is confirmed → TRACK (or ignored if already handled / unreadable) |
| TRACK | facing the bottle within 3.5° → APPROACH |
| APPROACH | within pick distance + 8 cm → ALIGN; obstacle in the way → sweep ±45°, **A\* detour**, back to TRACK |
| ALIGN | centred within 2.5° and at pick distance (camera or ultrasonic) → PICK |
| PICK | arm sequence done → TRANSPORT (retry up to 3×) |
| TRANSPORT | *find*: slot with the same number visible (or inferred from neighbours) → *go*: at place distance → DROP |
| DROP | released → VERIFY |
| VERIFY | gripper empty; camera sees the bottle at the slot → `verified`, else `delivered` → SEARCH |
| RETURN_HOME | A\* to the start pose; re-plans after every obstacle stop |

### Safety rules (AI can never bypass them)

| Rule | Where | Action |
|---|---|---|
| Obstacle under threshold | firmware (every 20 ms) + validator | wheels stop; forward refused below 10 cm (5 cm on final approach); spoken "Obstacle detected" |
| Emergency stop | dashboard button / Space key / voice / firmware | latched in firmware and Pi; arm frozen; cleared only from dashboard or keyboard |
| Communication loss | firmware watchdog 3 s + Pi link check | wheels stop; mission paused; logged |
| Low battery | controller | motors refused (arm may go home); mission paused; spoken |
| Navigation error | mission | 4 failed drive pulses in a row (not obstacles) → stop + pause |
| Object lost in transport | mission | carried bottle seen standing on the floor → stop, re-acquire it |
| Wheels stuck / slipping | monitor.py | 3 drive pulses with no image change and no distance change → back off + turn; repeated → pause |
| Wrong number at pick / place | monitor.py | another confirmed number nearer the aim point, or weak vote → back off and re-read; give up after 2 |
| Too close to the platform | monitor.py | ultrasonic < approach_min + 1.5 cm → back off before placing |
| Target lost | monitor.py | turn back toward the last seen bearing (2 tries) before a new search |
| AI source | validator | `ai` may only use mode / mission / status / stop — never drive, scan, move the arm, or clear an e-stop |

---------------------------------------------------------------------------------------------------------------

## 2. Code

New in v4: `main/bytetrack.py`, `registry.py`, `navigation.py`, `planner.py`, `speech.py`,
`static/index.html` (new dashboard), `tools/make_yolo_dataset.py`, `tests/test_master_spec.py`.
Changed: `mission.py` (spec states, A\*, VERIFY, safety rules), `handwritten.py` (tracked read-once detector,
YOLO plug-in), `vision.py`, `controller.py`, `safety.py`, `app.py`, `webapp.py`, `commands.py`, `settings.py`,
`config.json`, `run.py` (rotating log), `sim.py` (obstacles), `scripts/fef4sd-robot.service`. See CHANGES.md.

---------------------------------------------------------------------------------------------------------------

## 3. Deployment (Raspberry Pi 5, Raspberry Pi OS Bookworm 64-bit)

1. **Arduino** — upload `arduino/fef4sd_robot/fef4sd_robot.ino` (needs the *Adafruit Motor Shield V1* library).
2. **Pi system packages**
   ```bash
   sudo raspi-config nonint do_i2c 0                  # PCA9685
   sudo apt update && sudo apt install -y python3-opencv python3-numpy python3-venv espeak-ng libportaudio2 i2c-tools
   i2cdetect -y 1                                     # expect 40 (PCA9685)
   ```
3. **Code**
   ```bash
   cd ~/FEF4SD_Robot
   python3 -m venv --system-site-packages .venv && . .venv/bin/activate
   pip install -r requirements.txt
   python -m pytest -q tests                          # 59 tests, ~15 s
   python run.py --simulate                           # dashboard with the simulator, no hardware
   ```
4. **Calibrate** — `python tools/wiring_test.py` (motor map), `python tools/calibrate_arm.py` (poses; check that
   shoulder 175° is the lowest reach), measure `drive.forward_cm_per_s` and `drive.turn_deg_per_s` (dead
   reckoning and A\* depend on them), measure `vision.bottle_digit_cm` / `slot_digit_cm`.
5. **AI planner (optional)**
   ```bash
   curl -fsSL https://ollama.com/install.sh | sh
   ollama pull qwen2.5:1.5b                           # ~1 GB; 0.5b is faster, 3b smarter but slow on a Pi
   ```
   then `"llm": {"ollama_enabled": true}` in config.json.
6. **Voice (optional)** — USB microphone + speaker. `pip install faster-whisper sounddevice`; download a Piper
   release for *aarch64* (the `piper` binary on PATH) and a voice such as `en_US-lessac-medium.onnx` + `.json`
   into `models/piper/`. Set `"voice": {"enabled": true}`. Without Piper, espeak-ng speaks.
7. **Start at boot**
   ```bash
   sudo cp scripts/fef4sd-robot.service /etc/systemd/system/
   sudo nano /etc/systemd/system/fef4sd-robot.service      # set FEF4SD_TOKEN to your own access code
   sudo systemctl enable --now fef4sd-robot && journalctl -u fef4sd-robot -f
   ```
   Restarts automatically after a crash (the Arduino watchdog has already stopped the wheels). Logs:
   `data/logs/robot.log` (rotating). Dashboard: `http://<pi-ip>:8080/?t=<access code>`.

**Pi 5 performance notes** — OpenCV limited to 4 threads; webcam forced to MJPG 640×480; vision ~10–15 fps
with the ink detector (measured in the simulator on a PC, not yet on a Pi 5); Whisper `tiny.en` int8 is the
model to start with (try `base.en` if accuracy is poor; not measured here because nothing could be installed); run Ollama with a ≤1.5 B model so the vision loop keeps its CPU (or move Ollama to a laptop on the same
network: set `llm.ollama_url`). For YOLO export to NCNN (`yolo export … format=ncnn`).

---------------------------------------------------------------------------------------------------------------

## 4. Testing

| Step | Command / action | Pass when |
|---|---|---|
| Unit + integration | `python -m pytest -q tests` | 59 passed |
| Simulation | `python run.py --simulate --autostart --bottles 3` and open the link | bottles delivered to matching slots; pipeline shows the states; registry fills |
| Vision on real photos | `python tools/train_handwritten.py --evaluate` | ≥ 90 % (current 47/48) |
| Wiring | `python tools/wiring_test.py` | forward, spin left, spin right all correct |
| Safety, bench (wheels off the ground) | hold a hand 8 cm in front, press forward | refused / stops, "Obstacle detected" |
| | press E-STOP during a move | stops instantly; nothing moves until cleared |
| | unplug the Arduino USB while driving | wheels stop within 3 s; mission paused |
| | AI planner: "drive forward 1 metre" | empty plan, nothing moves |
| Arm | dashboard sliders, then HOME / READY / REACH | no servo hits a mechanical end; limits respected |
| Floor | one bottle, then three; then an obstacle between robot and bottle | picks, delivers, VERIFY; detours around the obstacle |
| Return home | drive away in manual, press RETURN HOME | robot returns to within ~10–30 cm (dead reckoning) |

Simulator results for this version (6 random layouts × 3 bottles, 220 s each): **13/18 delivered, 0 to a wrong
slot**; A\* return-home test around an obstacle: 0 collisions in 6/6 runs.

---------------------------------------------------------------------------------------------------------------

## 5. Future improvements

1. **ArUco floor markers** (deferred by choice): drift-free world X/Y; would make RETURN_HOME exact and the
   registry map reliable over long runs. The registry and navigator already use a world frame, so markers only
   need to correct `Navigator.x/y/heading`.
2. **Wheel encoders** — the single biggest improvement to dead reckoning for little cost.
3. **Train YOLOv8n** on recorded camera frames (`tools/make_yolo_dataset.py --record`), export to NCNN, set
   `vision.detector = "yolo"`; then the reader runs on cleaner crops at longer range.
4. **Gripper feedback** (a limit switch or FSR) so PICK and VERIFY know for certain the bottle is held.
5. **More ultrasonic sensors** (left/right) — side obstacles are currently invisible while driving.
6. **Wake word** ("robot …") in front of Whisper for noisy classrooms.
7. **ROS 2** bridge for SLAM (`tools/ros2_observer.py` is a starting point).
