"""Configuration loading: config.json is merged over DEFAULTS so it may be partial."""
import copy
import json
import os
import secrets
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.json"

DEFAULTS = {
    "start_mode": "manual",           # "auto" | "manual"; manual is the safe power-on state
    "simulate": False,                # True = no hardware: simulated robot world + camera
    "camera": {
        "source": 0,                  # index, video path, or "images:<folder>" for testing
        "width": 640, "height": 480,
        "hfov_deg": 60.0,             # horizontal field of view of the webcam
    },
    "cameras": {
        "front": {
            "source": 0, "width": 640, "height": 480, "hfov_deg": 60.0,
            "homography": "data/ik_homography.json",
        },
        "wrist": {
            "enabled": False, "source": 2, "width": 640, "height": 480, "hfov_deg": 60.0,
            "homography": "data/ik_homography_wrist.json",
        },
    },
    "workbench": {
        "enabled": True,
        "map_path": "data/workbench_map.json",
        "grid_pitch_cm": 10.0,
        "max_reproj_px": 4.0,
        "overlay": True,
    },
    "serial": {"port": "/dev/ttyACM0", "baud": 115200, "timeout_s": 0.3},
    "drive": {
        "speed": 150,                 # 0..255 PWM for forward/back
        "turn_speed": 180,
        "max_speed": 200,             # hard cap enforced by the safety validator
        "pulse_ms": 250,              # duration of one manual/auto movement pulse
        "max_pulse_ms": 1500,
        "turn_deg_per_s": 85.0,       # measured: degrees turned by a 1.0 s pulse at turn_speed (calibrate!)
        "turn_carry_gain": 1.0,       # turn with a vial in the carry pose / turn with an empty gripper, same pulse (measure!)
        "turn_ramp_ms": 0.0,          # start-up loss: a pulse of ms turns turn_deg_per_s * (ms - ramp) / (1000 - ramp)
        "forward_cm_per_s": 14.0,     # measured speed at `speed` (calibrate!)
    },
    "safety": {
        "obstacle_stop_cm": 10.0,     # no forward motion closer than this (except final approach)
        "approach_min_cm": 5.0,       # absolute minimum, enforced in Arduino firmware as well
        "comms_watchdog_s": 2.0,      # no Arduino reply for this long => stop + red light
        "min_battery_pct": 8.0,       # below this the mission pauses and motors are refused
    },
    "motors": {
        # How M1..M4 on the L293D shield are really wired: side (L/R) and polarity ("-" = runs backwards).
        # Sent to the Arduino at start-up (MAP command). Find yours with: python tools/wiring_test.py
        "map": ["L", "L", "R", "R"],
        "trim": [1.0, 1.0, 1.0, 1.0],  # per-motor PWM scale (0.50..1.25) sent via TRIM
    },
    "pca9685": {"i2c_bus": 1, "address": 64, "frequency_hz": 50, "min_us": 500, "max_us": 2500},
    "arm": {
        # PCA9685 channels from the robot document
        "channels": {"base": 0, "shoulder": 1, "elbow": 2, "gripper": 3},
        # hard limits in degrees (the validator clamps every request to these)
        "limits": {"base": [10, 170], "shoulder": [20, 175], "elbow": [20, 160], "gripper": [30, 120]},
        # named poses [base, shoulder, elbow, gripper]  -- CALIBRATE with tools/calibrate_arm.py
        "poses": {
            "home":       [90, 110, 150, 60],
            "carry":      [90, 100, 120, 100],
            "pick_ready": [90, 80, 100, 35],
            "pick_reach": [90, 175, 70, 35],      # shoulder 175 = lowest reach, for small bottles
            "place_ready": [90, 80, 100, 100],
            "place_reach": [90, 62, 72, 100],
        },
        "gripper_open": 35, "gripper_closed": 100,     # this robot's gripper closes at the HIGHER angle
        "step_deg": 2.0, "carry_step_deg": 1.0, "close_step_deg": 0.5, "step_delay_s": 0.015,   # slow, smooth motion
    },
    "rgb": {
        "backend": "gpio",            # "gpio" | "none"
        # the document lists GPIO7 for the RGB light; green/blue pins are assumptions
        "pins": {"red": 7, "green": 8, "blue": 25},
        "common_anode": False,
    },
    "proximity": {
        # 5 inductive NPN-NO sensors on the UNO (firmware 2.1+, PRX command): 4 corners face down and see the
        # metal table (no metal = table edge), COL faces forward and touches the steel column.
        # Set enabled false for wheels-lifted bench tests (lifted wheels read as "edge" everywhere).
        "enabled": False,
        "sensors": ["FL", "FR", "RL", "RR", "COL"],
    },
    "battery": {
        # mode "battery": A2 reads a Li-ion pack -> state of charge in %.
        # mode "supply":  A2 reads the regulated 20 V USB-PD bus -> volts only (a PD power bank holds 20 V
        #                 until it shuts off, so there is no state of charge); below supply_min_v = sagging.
        "mode": "battery",
        "supply_min_v": 17.0,
        "enabled": True,              # set false on bench if Arduino A2 divider is unwired
        "cells": 2,                   # 2S Li-ion pack
        "divider_ratio": 3.0,         # (R1+R2)/R2 of the divider on Arduino A2
        "empty_v_per_cell": 3.3, "full_v_per_cell": 4.15,
    },
    "vision": {
        "detector_model": "output/models/bottle_yolo.pt",   # optional (ultralytics); classical is the fallback
        "digit_model": "output/models/digit_knn.npz",
        "confidence_threshold": 0.35,
        "label_min": 1, "label_max": 20,
        "bottle_height_cm": 8.0,      # measure your bottle (cap top to base)
        "marker_width_cm": 6.0,       # width of the numbered card on the platform
        "number_vote_window": 7, "number_vote_min": 3,
        "use_tesseract_fallback": True,
        "stream_fps": 8,
        # Optional, most reliable way to tell slot cards from bottle labels: print the slot cards on
        # coloured paper and give its HSV range here, e.g. yellow: {"lower": [18, 80, 120], "upper": [38, 255, 255]}.
        # null = decide by the bottle cap (labels with no cap in view are judged by what the robot is doing).
        "slot_card_hsv": None,
        # Production hardware default: Stage 1 Vial/DOD ONNX + Stage 2 DigitCNN printed label reader (all 123 workbench IDs)
        "detector": "vial",
        "hand_model": "output/models/hand_digits.npz",   # made by tools/train_handwritten.py from data/dataset_real/
        "printed_digit_model": "output/models/printed_digits.onnx",
        "seq_ocr_model": "output/models/label_crnn.onnx",
        "ocr_backend": "ensemble",
        "vial_model": "output/models/vial_detector.onnx",
        "vial_backup_model": "output/models/vial_detector_ssd.onnx",
        "vial_use_backup": False,
        "vial_embedder_enabled": True,
        "vial_embedder_model": "output/models/vial_embedder.onnx",
        "vial_embedder_bank": "output/models/vial_embeddings.npz",
        "yolo_imgsz": 640,
        "threads": 3,
        "valid_bottles": None,         # e.g. [1, 2, 3]; None = label_min..label_max
        "valid_slots": None,           # e.g. [1, 2, 3, 4, 5, 6, 7]
        "bottle_digit_cm": 0.9,        # height of the written number on a bottle label (measure yours)
        "slot_digit_cm": 4.0,          # height of the red number on the platform (measure yours)
        "extra_vial_numbers": [12],      # labels are checked against the workbench map's spot numbers (1-11, 21-31,
                                         # 100-714); vial numbers that are no spot go here, else 12 reads as "1" (D47)
        "min_digit_px": 12,            # smaller numbers are not read (too few pixels)...
        "min_detect_px": 6,            # ...but a pen mark on a white label this size still counts as "bottle seen"
        "max_box_height_ratio": 1.55,  # vial box taller than this x one vial at its floor distance = two vials: not read
        "hand_min_conf": 0.55,
        # ByteTrack + read-once: a number is read only for tracks whose number is not confirmed yet
        "number_audit_every": 10,      # re-check a confirmed bottle number every N frames of that track
        "slot_audit_every": 2,         # slot cards sit side by side: re-check more often
        "yolo_model": "output/models/labels_yolo.pt",   # used when detector == "yolo" (tools/train_yolo.py)
    },
    "mission": {
        "targets": "auto",            # "auto" or a list like [1,2,3,4,5]
        "center_tolerance_deg": 3.5,
        "pick_distance_cm": 9.0,      # ultrasonic distance at which the arm picks
        "place_distance_cm": 11.0,
        "max_search_turns": 6,        # full 360 deg sweeps (with a relocation between them) before giving up
        "explore_turn_deg": 120.0, "explore_cm": 60.0,
        "max_attempts_per_bottle": 3,
        "state_timeout_s": 60.0,
        "marker_order": "ascending_left_to_right",   # slot numbers grow to the right (or None to disable inference)
        "slot_pitch_cm": 10.0,           # centre-to-centre spacing of the platform slots (measure yours)
        "platform_read_range_cm": 55.0,  # approach the platform to this range before choosing a slot
        "place_on": "first_row",         # short arm (D43): vials go side by side on the raised plate's front row
                                         # (plate_row.py; needs the floor calibration), "slots" = numbered slots
        "click_refine_cm": 6.0,          # click targets / front-row spots: a sighting this near updates the point
        "allow_unlabeled_approach": True,    # drive toward a visible cap to read its number
        "read_range_cm": 25.0,           # distance at which the label is read
        "blind_range_cm": 28.0,          # below this the bottle may be out of frame: finish with ultrasonic
        "post_pick_back_cm": 25.0,       # back away from the vial rows after a pick, before searching for the slot
        "blind_lateral_cm": 2.0,         # final approach below the camera view: max sideways offset (grasp check fixes it)
        "verify_pick_by_vision": False,  # after lifting, check the bottle left its spot (needs calibration)
        "frame_max_age_s": 0.6,
        "align_band_cm": 8.0,            # ALIGN state (short pulses, tighter centring) within this of pick distance
        "verify_frames": 6,              # frames the VERIFY state looks for the placed bottle
        "lost_check": True,              # stop if the carried bottle is seen standing on the floor
        "lost_min_range_cm": 25.0,
        "nav_error_pulses": 4,           # this many failed drive pulses in a row = navigation error -> pause
        "return_home_at_end": True,      # after placing on the plate: drive back to where the mission started (D48)
        "home_tolerance_cm": 10.0,
        "obstacle_scan_deg": 45,         # sweep +-this after an obstacle stop to map its width for A*
    },
    "monitor": {                      # execution monitor (main/monitor.py): stuck, lost, wrong number, collision
        "enabled": True,
        "stuck_check": True,
        "min_image_change": 2.0,      # mean grey change (0-255) expected after a drive pulse
        "min_texture": 0.015,         # edge share needed before the image counts as a motion clue
        "min_progress_cm": 1.0,       # forward pulse with an echo < 120 cm must close at least this much
        "min_pulse_ms": 200,
        "stuck_strikes": 3,           # no-progress pulses in a row -> back off + turn
        "stuck_pause_after": 3,       # stuck episodes in one state -> pause for the operator
        "reacquire_tries": 2,         # turns toward the last bearing before a lost target is given up
        "reacquire_max_deg": 45.0,
        "conflict_check": True,       # another confirmed number nearer the aim point -> do not pick / place
        "conflict_deg": 6.0,
        "min_vote_share": 0.6,
        "conflict_retries": 2,
        "platform_min_cm": None,      # None = safety.approach_min_cm + 1.5
    },
    "navigation": {
        "cell_cm": 5.0, "grid_cells": 120,   # 6 m x 6 m occupancy grid around the start pose
        "inflate_cm": 18.0,                  # obstacles are grown by the robot half-width (~10) + margin for A*
        "max_sensor_cm": 150.0,
    },
    "web": {
        "enabled": True, "host": "0.0.0.0", "port": 8080,
        "token": "",                  # empty => a random token is generated at every start
        "manual_deadman_s": 0.6,
    },
    "voice": {
        "enabled": False,
        "engine": "whisper",          # "whisper" (faster-whisper / openai-whisper) with Vosk as fallback, or "vosk"
        "whisper_model": "tiny.en", "whisper_threads": 4,
        "vosk_model_path": "output/models/vosk-model-small-en-us-0.15",
        "sample_rate": 16000, "device": None,
        "energy_gate": 0.015, "max_utterance_s": 4.0, "silence_tail_s": 0.6,
        "tts_enabled": True,          # Piper -> espeak-ng -> text only
        "piper_bin": "piper", "piper_model": "output/models/piper/en_US-lessac-medium.onnx",
    },
    "llm": {"ollama_enabled": False, "ollama_url": "http://127.0.0.1:11434/api/chat", "ollama_model": "qwen2.5:1.5b"},
    "memory": {"db_path": "data/robot.db"},
}


def turn_deg(drive, ms):
    """Degrees a pivot pulse of `ms` at turn_speed turns. Short pulses lose the motor start-up (`turn_ramp_ms`);
    a 1.0 s pulse turns `turn_deg_per_s` by definition (that is how it is calibrated)."""
    rate, lag = float(drive["turn_deg_per_s"]), float(drive.get("turn_ramp_ms", 0.0))
    return max(0.0, rate * (float(ms) - lag) / (1000.0 - lag))


def turn_ms(drive, deg):
    """Pulse length (ms) that turns `deg` degrees at turn_speed (inverse of turn_deg)."""
    rate, lag = float(drive["turn_deg_per_s"]), float(drive.get("turn_ramp_ms", 0.0))
    deg = abs(float(deg))
    return 0.0 if deg <= 0 else lag + deg * (1000.0 - lag) / rate


def _merge(base, override):
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def _load_dotenv(env_path=None):
    """Populate os.environ from .env without overriding already-set variables."""
    p = Path(env_path) if env_path else (ROOT / ".env")
    if not p.is_file():
        return
    for raw in p.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        k, v = k.strip(), v.strip()
        if len(v) >= 2 and v[0] == v[-1] and v[0] in ("'", '"'):
            v = v[1:-1]
        if k:
            os.environ.setdefault(k, v)


def load_config(path=None, overrides=None):
    _load_dotenv()
    path = Path(path) if path else CONFIG_PATH
    user = {}
    if path.exists():
        with path.open("r", encoding="utf-8") as f:
            user = json.load(f)
    cfg = _merge(DEFAULTS, user)
    cfg = _merge(cfg, overrides or {})
    validate(cfg)
    if not cfg["web"].get("token"):
        cfg["web"]["token"] = os.environ.get("ROBOT_TOKEN") or secrets.token_urlsafe(9)
    if "port" not in ((overrides or {}).get("web") or {}):
        ep = os.environ.get("ROBOT_PORT")
        if ep:
            try:
                cfg["web"]["port"] = int(ep)
            except ValueError:
                pass
    cfg["_root"] = str(ROOT)
    return cfg


PROX_BITS = {"FL": 0x01, "FR": 0x02, "RL": 0x04, "RR": 0x08, "COL": 0x10}   # UNO firmware 2.1 PRX mask bits


def prox_mask(cfg):
    """PRX bit mask from config.proximity (0 = all sensors ignored)."""
    px = cfg.get("proximity") or {}
    if not px.get("enabled", False):
        return 0
    m = 0
    for name in px.get("sensors", []):
        m |= PROX_BITS[name]
    return m


def validate(cfg):
    if cfg["start_mode"] not in ("auto", "manual"):
        raise ValueError("start_mode must be 'auto' or 'manual'")
    d = cfg["drive"]
    if not (0 < d["speed"] <= d["max_speed"] <= 255 and 0 < d["turn_speed"] <= d["max_speed"]):
        raise ValueError("drive speeds must satisfy 0 < speed <= max_speed <= 255")
    for name, (lo, hi) in cfg["arm"]["limits"].items():
        if not (0 <= lo < hi <= 180):
            raise ValueError(f"arm limit for {name} must be within 0..180")
    for pname, pose in cfg["arm"]["poses"].items():
        for (jname, (lo, hi)), angle in zip(cfg["arm"]["limits"].items(), pose):
            if not lo <= angle <= hi:
                raise ValueError(f"pose '{pname}' {jname}={angle} is outside its limits {lo}..{hi}")
    m = cfg["motors"]["map"]
    if not (isinstance(m, list) and len(m) == 4 and all(t in ("L", "L-", "R", "R-") for t in m)):
        raise ValueError('motors.map must list 4 entries, each "L", "L-", "R" or "R-" (motor M1..M4)')
    tr = cfg["motors"].get("trim", [1.0, 1.0, 1.0, 1.0])
    if not (isinstance(tr, list) and len(tr) == 4 and all(isinstance(x, (int, float)) and 0.5 <= float(x) <= 1.25 for x in tr)):
        raise ValueError("motors.trim must list 4 floats within 0.50..1.25")
    px = cfg.get("proximity") or {}
    bad = [n for n in px.get("sensors", []) if n not in PROX_BITS]
    if bad:
        raise ValueError(f"proximity.sensors: unknown sensor(s) {bad}; use {list(PROX_BITS)}")
    if cfg["battery"].get("mode", "battery") not in ("battery", "supply"):
        raise ValueError('battery.mode must be "battery" or "supply"')
    v = cfg["vision"]
    hsv = v.get("slot_card_hsv")
    if hsv is not None and not (isinstance(hsv, dict) and len(hsv.get("lower", [])) == 3 and len(hsv.get("upper", [])) == 3):
        raise ValueError('vision.slot_card_hsv must be null or {"lower": [h, s, v], "upper": [h, s, v]}')
    if not 1 <= v["label_min"] <= v["label_max"] <= 99:
        raise ValueError("label_min/label_max must be within 1..99")


def resolve(cfg, rel):
    p = Path(rel)
    return p if p.is_absolute() else Path(cfg["_root"]) / p
