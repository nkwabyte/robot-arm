# Changes - 14 December 2026 (execution monitor)

Idea from Park, Hoshi & Kemp (2017), *A Multimodal Anomaly Detector for Robot-Assisted Feeding*: compare what the
sensors show with a normal execution of the current step, stop or retry as soon as they disagree, and log every
anomaly. Here the checks are per-state rules; every anomaly is stored so a learned detector can be trained later.

* `fef4sd/monitor.py` (new): `FailureMonitor`. Never moves the robot; returns a verdict the mission acts on.
* `mission.py` uses it for five failures:

| Failure | Detected by | Mission reaction |
|---|---|---|
| Wheels stuck / slipping | after each drive pulse of >= 200 ms that ran its full time: camera image barely changed (only judged when the view has texture) and/or the ultrasonic distance did not close; 3 pulses in a row | back off 400 ms, turn 20 deg (alternating side); 3 episodes in one state -> pause for the operator |
| Bottle / slot lost from view | existing lost counter (10 frames) | first turn back toward the last bearing it was seen at (up to 2 tries), then SEARCH as before |
| Wrong number | before PICK and before DROP: another object with a different confirmed number is nearer the aim point, or the target's reads agree < 60 % | back off 600 ms and re-read (TRACK / TRANSPORT find); after 2 retries give up on that bottle / set it down |
| Collision with the platform | ultrasonic below `approach_min_cm` + 1.5 cm after a pulse toward the slot, and before releasing | back off 300 ms, then continue |
| Missed grasp | existing `verify_pick_by_vision` camera check | now also logged as an anomaly |

* Every anomaly: spoken/logged message + row in the `events` table (kind `anomaly`, with state, reason, action).
  Mission snapshot has `anomalies` (counts per failure for the current run).
* Config: new `monitor` section (settings.py defaults + config.json); `"enabled": false` turns it all off.
* `tests/test_monitor.py`: 11 tests. All 59 tests pass.
* Simulator, 3 bottles, seeds 1-6, one run each: **17/18 placed, 0 on a wrong slot** (before this change, same
  seeds: 12/18, 0 wrong). Most of the gain comes from looking back toward a lost bottle instead of starting a new
  360 deg search. Not yet measured on the real robot.

# Changes - 11 December 2026 (click-to-target, inverse kinematics)

## Click-to-target
* `fef4sd/targeting.py` (new): select the object to pick and the place to put it by clicking the camera view.
  Bottles are followed by ByteTrack ID / number; other objects by GrabCut + CSRT (template re-match if lost).
  After a turn, targets are re-found from their remembered world bearing; a match must have a similar size and
  must not contradict an already-read number (slot IDs can jump to the neighbouring card).
  Floor destinations use the IK floor calibration and the robot's pose.
* `mission.py`: `start_click()` and the click task (TRACK, APPROACH, ALIGN, PICK, TRANSPORT, DROP): steers only on
  fresh sightings, moves toward the remembered bearing when the target flickers out of view, A* around obstacles
  on the way to a floor point, turns back toward a clicked slot before sweeping.
* `vision.py`: frame observers now run before the frame is published, so the mission always sees their results.
* Dashboard: SELECT OBJECT / SELECT PLACE / GO / CLEAR under the camera, target and place drawn on the video and
  the floor map. API: `POST /api/click`, mission op `click` (validated by the safety guard; refused on low battery).
* Simulator: floor calibration generated from the simulated camera. `tests/test_click_target.py`: 7 tests.
* Simulator results: floor placement 0.6-6.6 cm from the clicked point (6 runs); slot placement within 1 cm of
  the slot (3 runs); generic tracker picks a nearby unlabelled target; autonomous mission unchanged (8/9, 0 wrong).

## Inverse kinematics (fixed camera)
* `fef4sd/ik.py`, `tools/calibrate_ik.py`, `tools/ik_pick.py`, `tests/test_ik.py`; `arm.ik` in config.json.

# Changes - 8 December 2026 (v4, FEF-AI4SD master engineering prompt)

Read ARCHITECTURE.md first (architecture, deployment, testing, future work). Decisions: upgrade, not rewrite;
own handwritten reader only (no EasyOCR); ink detector now with a YOLOv8n plug-in for later; no ArUco.

## Vision
* `fef4sd/bytetrack.py` (new): ByteTrack (Kalman filter + high/low score association) -> persistent track IDs.
  The centre-distance fallback is OFF by default: in the simulator it moved a confirmed number to the neighbouring
  slot card after a turn and caused wrong placements; a new ID and a fresh read are safer.
* `fef4sd/handwritten.py`: `TrackedHandwrittenDetector` - the number is read only until a track has 3 agreeing
  reads, then checked every 10 frames (slots: every 2); 3 (slots: 2) disagreeing checks withdraw it.
  Typical: ~5 reads in 40 frames instead of 40. `YoloCandidates`: YOLOv8n boxes -> same reader.
* `tools/make_yolo_dataset.py` (new): records camera frames and auto-labels them (classes bottle_label,
  slot_number) with the ink detector, with previews to review. `tools/train_yolo.py --out` added.
* Camera forced to MJPG; OpenCV limited to 4 threads (Pi 5). Track IDs drawn on the video.

## Registry and navigation
* `fef4sd/registry.py` (new): object registry (track ID, number, world X/Y, target, confidence, last seen,
  status) in memory + SQLite table `objects`.
* `fef4sd/navigation.py` (new): dead-reckoned pose (speed-scaled; obstacle stops measured with the ultrasonic),
  occupancy grid (sonar cone + 12 cm depth per echo), A* with 18 cm margin, soft near start/goal, no corner cutting.

## Mission (`fef4sd/mission.py`)
* States renamed/added per spec: SEARCH, DETECT, TRACK, APPROACH, ALIGN, PICK, TRANSPORT (find/go), DROP,
  VERIFY, COMPLETE, RETURN_HOME (+ PAUSED, FAILED).
* Obstacle on the way to a bottle or home: sweep +-45 deg to map its width, then A* detour / re-plan.
* New safety rules: navigation error (4 failed pulses in a row -> pause), object lost in transport.
* `stop` and `return_home` operations; `mission.return_home_at_end` option.

## Safety / controller
* `safety.py`: source `ai` may only issue mode / mission / status / stop. Mission start/resume/return home
  refused on low battery. Unknown mission operations refused.
* `controller.py`: communication-loss rule (stop + pause), low battery pauses the mission, events for speech,
  e-stop and safety rules logged to the database, pose + grid updated from every pulse and ultrasonic sample.

## AI planner, voice, dashboard
* `fef4sd/planner.py` (new): Ollama/Qwen2.5 JSON plans of high-level actions, validated; rule-based fallback.
* `fef4sd/speech.py` (new): Whisper (faster-whisper / openai-whisper) -> Vosk fallback; Piper -> espeak-ng.
  Spec phrases spoken on events. Voice commands added: stop mission, return home, pick object N, status report.
  (`voice.py` stays only for the --console input.)
* `fef4sd/static/index.html`: new "FEF-AI4SD BOT CONTROL" dashboard. Old page at `/classic`.
  New API: `/api/joystick`, `/api/servo`, `/api/pose`, `/api/planner`, `/api/home/set`, `/api/logs`.

## Other
* `settings.py` defaults now match config.json for the gripper (open 35, closed 100) and poses.
* `run.py`: rotating log file `data/logs/robot.log`. Service file: restart delay, groups, start limit.
* `sim.py`: obstacles for A* tests; exact pulse timing. `tests/test_master_spec.py`: 15 new tests (31 total).

## Not tested here (no network to install them)
Whisper, Piper, Ollama/Qwen2.5 and ultralytics/YOLO were not installed or run. Their code paths have fallbacks,
and the planner validation, voice command parsing and spoken-event logic are tested without them.

# Changes - 3 December 2026

Fixes for: wrong drive directions, gripper open/close swapped, bottle labels detected as slots.

## 1. Drive directions (forward went backward, left/right did not turn)
The Pi software sent the right commands (left = `DRV -140 140`, right = `DRV 140 -140`); the cause is the
motor wiring on the L293D shield. Both turns moving the robot the same way cannot be fixed by flipping a whole
side, so the firmware could not compensate.

* `arduino/fef4sd_robot/fef4sd_robot.ino` -> version 1.1
  * each motor M1..M4 now has its own side and polarity (`MAP` command), sent by the Pi at start-up;
  * `MOT <n> <speed> <ms>` spins one motor alone (for the wiring test);
  * all safety rules unchanged (time limit, obstacle stop, 3 s watchdog, e-stop latch).
* `config.json` -> new `"motors": {"map": [...]}`. Set to `["L-","L-","R-","R-"]` (all motors reversed) because
  forward went backward; **run `tools/wiring_test.py` to measure the real map** - it also finds motors that are
  on the wrong side, which is what stops the robot turning.
* `tools/wiring_test.py` (new): guided test, checks forward / spin left / spin right and saves the map.
* `fef4sd/serial_link.py`, `fef4sd/app.py`, `fef4sd/settings.py`: send and validate the map.

## 2. Gripper open/close swapped
* `config.json`: `gripper_open` 100 -> 35, `gripper_closed` 35 -> 100, and the gripper angle (4th value) of the
  poses swapped the same way (carry, pick_ready, pick_reach, place_ready, place_reach). `home` unchanged.
* `fef4sd/sim.py`: the simulator now works whichever way the gripper servo is mounted.

## 3. Bottle labels detected as slots
Cause: a label counted as a bottle only if a cap was found at the exact spot above it; every other label became
a slot. With the camera on the arm, the cap is often above the top of the picture when close to a bottle.

`fef4sd/vision.py`, `fef4sd/app.py`: a label whose cap position is outside the picture is now decided by context:
* a label in a row of equal labels, or whose number was just seen as a slot card -> slot;
* the bottle the mission is already approaching (number read earlier with its cap in view) -> bottle;
* MANUAL mode, nothing carried -> bottle;   carrying a bottle -> slot.
Optional and most reliable: print the slot cards on coloured paper and set `vision.slot_card_hsv`
(e.g. yellow `{"lower": [18, 80, 120], "upper": [38, 255, 255]}`) - then the colour alone decides.

Checked in simulation (160 frames, bottle-only and card-only scenes):
| Case | Before | After | After + yellow cards |
|---|---|---|---|
| Bottle with cap out of view called a slot | 15 / 15 | 0 / 15 | 0 / 15 |
| Slot card called a bottle | 0 / 80 | 0 / 80 | 0 / 80 |
| Same, robot in the opposite context | - | cards 0, bottles 16 | 0 and 0 |

Full simulated missions (3 layouts x 4 bottles, same load): before 5/12 placed, after 10/12, no bottle on a
wrong slot in either. The simulator cannot reproduce your real camera angle and bottles: check the live view.

## Tests
4 new tests (motor map validation, gripper, cap-out-of-view bottle, slot cards still found): 13/13 pass.

# Changes - 7 December 2026: real bottles, handwritten numbers, shoulder 175, auto mode

## Vision for the real set-up (new `fef4sd/handwritten.py`, now the default detector)
Your bottles mostly have no cap and the numbers are handwritten, so the old "find the black cap" detector
read only 2 of 29 photos correctly and called 4 bottles "slots". The new detector decides by INK COLOUR:
* black/dark pen on a white paper label -> **bottle**
* red marker on the platform             -> **slot**
Digits are read by a k-nearest-neighbour reader trained on your own photos (`dataset_real/`), turned through
all angles, so bottles lying down and slots seen from any side are read.

| Test on your photos | Result |
|---|---|
| Leave-one-photo-out reading (model never saw that photo) | 47 / 48 correct, 1 wrong |
| 27 bottle photos: number found | 27 / 27 (1 stray extra reading), 0 called a slot |
| 20 slot photos: seen as slot | 19+ / 20, 0 called a bottle |
| Red ink in bottle photos vs slot photos | 0-19 px vs 980-5,640 px (clean split) |

Caveats: several photos show the same physical label, so expect lower accuracy on brand-new labels - add photos
taken from the robot's own webcam to `dataset_real/` and re-run `python tools/train_handwritten.py --evaluate`.
6 and 9 look identical when rotated: the reader merges them and uses `vision.valid_slots` / `valid_bottles`
to decide; with both 6 and 9 in use the number is not reported (underline one of them).

New settings (`config.json` -> vision): `detector`, `hand_model`, `valid_bottles` [1,2,3], `valid_slots` [1..7],
`bottle_digit_cm` 0.9 and `slot_digit_cm` 4.0 (**measure yours** - they set the distance estimate),
`min_digit_px` 12 (smaller numbers are not read), `min_detect_px` 6 (a smaller pen mark on white paper still
counts as "bottle seen, go closer"). `detector: "classical"` brings back the old printed-label detector.

## Shoulder servo up to 175 degrees
`arm.limits.shoulder` 160 -> **175**, and the `pick_reach` pose now uses shoulder **175** (lowest reach for small
bottles). The elbow/base angles of `pick_reach` still need calibrating on your arm (`python calibrate_arm.py`).
Make sure 175 really is "down" on your arm and nothing hits the chassis before running AUTO.

## Auto mode: scan -> bottle found? -> go and pick
The mission turns a full 360 deg in steps, looking for bottles:
* **bottle found** (even if the number is still too small to read): it says so, turns to it, drives closer
  until the number is read, then approaches to the pick distance and picks it, finds the slot with the same
  number and places it;
* **no bottle around here** after a full turn: it says so and relocates toward the most open direction
  (ultrasonic), up to `max_search_turns` times, then reports that no bottles were found.
Simulator, 3 layouts x 3 bottles: 8 / 9 placed, 0 on a wrong slot (before this change: 4-5 / 9).

## Tests
16 / 16 pass (new: real bottle photos are never slots, real slot photos are slots, shoulder reaches 175).
