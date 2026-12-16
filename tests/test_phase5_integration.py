"""Phase 5 integration tests: VialDetector + OOD rejection, synchronized ArmIK, Mission dual-cam, and /api/workbench."""
import json
from pathlib import Path

import cv2
import numpy as np

from main.app import Robot
from main.arm import ArmController
from main.pca9685 import NullPCA9685
from main.printed_digits import PrintedDigitReader
from main.settings import load_config
from main.vial_detector import TrackedVialDetector
from main.vision import annotate
from main.webapp import create_app
from tools.train_printed_digits import _render_label_bgr, build_training_data

ROOT = Path(__file__).resolve().parents[1]


def _reader(tmp_path):
    wb_map = json.loads((ROOT / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    mp = ROOT / "output" / "models" / "printed_digits.npz"
    if not mp.exists():
        mp = tmp_path / "printed_digits.npz"
        X, y = build_training_data(ROOT / "data" / "assets" / "bottle_source.jpg")
        np.savez_compressed(str(mp), X=X, y=y)
    return PrintedDigitReader(mp, valid_ids=wb_map["valid_ids"])


def test_vial_detector_rejects_ood_and_reads_once(tmp_path):
    reader = _reader(tmp_path)
    lbl = _render_label_bgr("26")
    scene = np.full((360, 480, 3), 120, np.uint8)
    # Place printed "26" inside a tall vial region on left, and an OOD object on right
    scene[120:230, 50:230] = lbl
    vial_box = [45, 70, 235, 290]
    ood_box = [310, 80, 420, 290]

    def stub_backend(_frame):
        return [
            {"kind": "vial", "box": vial_box, "score": 0.92},
            {"kind": "ood", "box": ood_box, "score": 0.95},
        ]

    det = TrackedVialDetector(stub_backend, reader, {"number_vote_min": 3, "number_vote_window": 7,
                                                    "number_audit_every": 10, "bottle_height_cm": 6.0}, f_px=554.0)
    # Run 5 frames: votes confirm on frame 3, frames 4 & 5 skip OCR (reads stays 3)
    for _ in range(5):
        bottles, markers, oods = det.observe(scene)
        assert markers == []
        assert len(oods) == 1 and oods[0]["box"] == ood_box
        assert len(bottles) == 1
    assert bottles[0]["stable_number"] == 26
    assert det.reads == 3

    vis = annotate(scene, {"bottles": bottles, "markers": markers, "ood": oods}, "TEST")
    assert vis.shape == scene.shape


def test_arm_synchronized_proportional_interpolation():
    class RecordingPCA(NullPCA9685):
        def __init__(self):
            super().__init__()
            self.history = []

        def set_angle(self, channel, angle):
            super().set_angle(channel, angle)
            self.history.append((channel, round(angle, 2)))

    cfg = load_config()
    cfg["arm"]["step_delay_s"] = 0.0
    pca = RecordingPCA()
    arm = ArmController(cfg, pca)
    arm.start()
    pca.history.clear()

    # Base +40 deg, shoulder +60 deg, elbow -60 deg -> 30 steps; base reaches 130 only on the final tick
    assert arm.move_to({"base": 130, "shoulder": 170, "elbow": 90}) is True
    base_writes = [a for ch, a in pca.history if ch == 0]
    shoulder_writes = [a for ch, a in pca.history if ch == 1]
    assert len(base_writes) == len(shoulder_writes) == 30
    assert base_writes[14] < 130.0
    assert base_writes[-1] == 130.0
    assert shoulder_writes[-1] == 170.0


def test_controller_ik_pick_and_place_with_fallback():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        assert robot.ctrl.request({"type": "mode", "mode": "manual"}, "cli")["ok"]
        # Reachable point in robot frame -> uses IK
        r_pick = robot.ctrl.request({"type": "pick", "number": 1, "target_xy": [0.0, 20.0]}, "manual")
        assert r_pick["ok"] and robot.ctrl.holding == 1

        r_place = robot.ctrl.request({"type": "drop", "platform": 1, "target_xy": [2.0, 21.0]}, "manual")
        assert r_place["ok"] and robot.ctrl.holding is None

        # Unreachable point -> falls back cleanly to calibrated poses
        r_fb = robot.ctrl.request({"type": "pick", "number": 2, "target_xy": [0.0, 95.0]}, "manual")
        assert r_fb["ok"] and robot.ctrl.holding == 2
    finally:
        robot.shutdown()


def test_mission_dual_camera_state_gating():
    class SpyCam:
        def __init__(self):
            self.calls = []
            self.active_name = "front"

        def set_active(self, name):
            self.active_name = name
            self.calls.append(name)
            return name

    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        spy = SpyCam()
        robot.mission.camera = spy
        robot.mission._set("SEARCH", "scan")
        robot.mission._set("ALIGN", "close")
        robot.mission._set("PICK", "grab")
        robot.mission._set("TRANSPORT", "carry")
        robot.mission._set("DROP", "place")
        robot.mission._set("VERIFY", "check")
        assert spy.calls == ["front", "wrist", "wrist", "front", "wrist", "wrist"]
    finally:
        robot.shutdown()


def test_webapp_workbench_endpoints():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        app = create_app(robot)
        tok = robot.cfg["web"]["token"]
        cli = app.test_client()
        hdr = {"X-Token": tok}

        # Toggle overlay & set target bullseye
        r = cli.post("/api/workbench", json={"overlay": False, "target_id": 6}, headers=hdr).get_json()
        assert r["ok"] is True
        assert r["workbench"]["overlay"] is False
        assert r["workbench"]["target_id"] == 6

        # Auto-lock against real workbench.jpg fed into robot.feed.frame
        wb_img = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
        robot.feed.frame = wb_img
        r2 = cli.post("/api/workbench", json={"lock": True, "overlay": True}, headers=hdr).get_json()
        assert r2["ok"] is True
        assert r2["workbench"]["locked"] is True
        assert r2["workbench"]["inliers"] >= 30

        # Invalid camera choice rejected
        r_bad = cli.post("/api/workbench", json={"camera": "rear"}, headers=hdr)
        assert r_bad.status_code == 400
    finally:
        robot.shutdown()
