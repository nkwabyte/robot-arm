"""Run:  python -m pytest -q tests     (or: python -m unittest discover tests)"""
import sys, time, unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main.autonomy.commands import parse_command
from main.hardware.pca9685 import angle_to_count
from main.core.settings import load_config


class Commands(unittest.TestCase):
    def t(self, s):
        return parse_command(s)

    def test_basic(self):
        self.assertEqual(self.t("emergency stop")["type"], "estop")
        self.assertEqual(self.t("stop")["type"], "stop")
        self.assertEqual(self.t("turn left")["direction"], "left")
        self.assertEqual(self.t("go forward 30 centimeters")["direction"], "forward")
        self.assertEqual(self.t("start")["op"], "start")
        self.assertEqual(self.t("auto mode")["mode"], "auto")
        self.assertEqual(self.t("manual")["mode"], "manual")

    def test_numbers(self):
        self.assertEqual(self.t("pick bottle 5")["number"], 5)
        self.assertEqual(self.t("pick bottle twelve")["number"], 12)
        self.assertEqual(self.t("drop on platform 7")["platform"], 7)

    def test_unknown(self):
        self.assertIsNone(self.t("banana smoothie"))
        self.assertIsNone(self.t(""))

    def test_estop_wins(self):
        self.assertEqual(self.t("stop emergency")["type"], "estop")


class Math(unittest.TestCase):
    def test_pca_counts(self):
        self.assertEqual(angle_to_count(0), 102)       # 500 us at 50 Hz, 4096 counts / 20 ms
        self.assertEqual(angle_to_count(180), 512)     # 2500 us
        self.assertTrue(angle_to_count(90) == 307)


class SimRobot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from main.app import Robot
        cfg = load_config(overrides={"web": {"token": "tok", "port": 0}})
        cls.robot = Robot(cfg, simulate=True, sim_bottles=3, sim_seed=1, sim_speed=40.0)
        from main.interface.webapp import create_app
        cls.c = create_app(cls.robot).test_client()

    @classmethod
    def tearDownClass(cls):
        cls.robot.shutdown()

    def post(self, path, body=None, tok="tok"):
        return self.c.post(path, json=body or {}, headers={"X-Token": tok} if tok else {})

    def test_auth(self):
        self.assertEqual(self.c.get("/api/state").status_code, 401)
        self.assertEqual(self.c.get("/api/state", headers={"X-Token": "bad"}).status_code, 401)
        self.assertEqual(self.c.get("/api/state", headers={"X-Token": "tok"}).status_code, 200)
        self.assertEqual(self.c.get("/healthz").status_code, 200)

    def test_manual_gating_and_estop(self):
        self.post("/api/mode", {"mode": "auto"})
        r = self.post("/api/manual", {"cmd": "forward"}).get_json()
        self.assertFalse(r["ok"])                                   # manual buttons refused in AUTO
        self.post("/api/mode", {"mode": "manual"})
        r = self.post("/api/manual", {"cmd": "left"}).get_json()
        self.assertTrue(r["ok"], r)
        self.assertTrue(self.post("/api/estop").get_json()["ok"])
        self.assertFalse(self.post("/api/manual", {"cmd": "left"}).get_json()["ok"])   # latched
        self.assertFalse(self.robot.handle_text("clear emergency", "voice")["ok"])      # voice cannot clear it
        self.assertTrue(self.post("/api/estop/clear").get_json()["ok"])
        self.assertTrue(self.post("/api/manual", {"cmd": "left"}).get_json()["ok"])

    def test_state_fields(self):
        s = self.c.get("/api/state", headers={"X-Token": "tok"}).get_json()
        for k in ("mode", "battery_pct", "mission", "dist_cm"):
            self.assertIn(k, s)

    def test_bad_input(self):
        self.assertEqual(self.post("/api/mode", {"mode": "fly"}).status_code, 400)
        self.assertEqual(self.post("/api/manual", {"cmd": "explode"}).status_code, 400)


if __name__ == "__main__":
    unittest.main()


# ---- fixes of 2026-12-03 -----------------------------------------------------------------------------------
def test_motor_map_validation():
    import pytest
    from main.core.settings import load_config
    cfg = load_config(overrides={"motors": {"map": ["L-", "R", "L", "R-"]}})
    assert cfg["motors"]["map"] == ["L-", "R", "L", "R-"]
    for bad in (["L", "L", "R"], ["L", "X", "R", "R"], "LLRR"):
        with pytest.raises(ValueError):
            load_config(overrides={"motors": {"map": bad}})


def test_gripper_open_close_follow_config():
    from main.hardware.arm import ArmController
    from main.hardware.pca9685 import NullPCA9685
    from main.core.settings import load_config
    cfg = load_config()
    arm = ArmController(cfg, NullPCA9685())
    arm.step_delay = 0
    arm.open_gripper()
    assert arm.angles["gripper"] == cfg["arm"]["gripper_open"]
    arm.close_gripper()
    assert arm.angles["gripper"] == cfg["arm"]["gripper_closed"]


def test_gentle_with_closed_jaws():
    """Closing is slow; with the jaws closed the arm takes small steps and eases in and out. Open jaws: as before."""
    from main.hardware.arm import ArmController
    from main.hardware.pca9685 import NullPCA9685
    from main.core.settings import load_config
    cfg = load_config()
    arm = ArmController(cfg, NullPCA9685())
    arm.step_delay, sent = 0, []
    write = arm._write
    arm._write = lambda j, a: (sent.append((j, a)), write(j, a))

    def steps(joint, move):
        sent.clear()
        first = arm.angles[joint]
        move()
        q = [first] + [a for j, a in sent if j == joint]
        return [abs(b - a) for a, b in zip(q, q[1:])]
    arm.open_gripper()
    assert max(steps("base", lambda: arm.move_to({"base": 130}))) > 1.5
    assert max(steps("gripper", arm.close_gripper)) <= cfg["arm"]["close_step_deg"] + 1e-6
    d = steps("base", lambda: arm.move_to({"base": 70}))
    assert arm.angles["base"] == 70 and max(d) <= 1.5 * cfg["arm"]["carry_step_deg"] + 0.01
    assert d[0] < 0.2 * max(d) and d[-1] < 0.2 * max(d)
    assert max(steps("gripper", arm.open_gripper)) > 1.0            # letting go is not slowed


def _label_scene(cap_in_view, n=7):
    """A single bottle seen up close: if cap_in_view is False the cap is above the top of the picture."""
    from main.core.settings import load_config
    from main.hardware.sim import SimWorld
    cfg = load_config(overrides={"vision": {"detector": "classical"}})   # printed-label code path
    w = SimWorld(cfg, n_bottles=1, seed=3, numbers=[n])
    w.slot_x = {}
    w.bottles = {n: (0.0, 0.0)}
    w.x, w.y, w.psi = 0.0, -18.0, 0.0
    frame = w.render()
    if not cap_in_view:
        import numpy as np
        f, r = w._rel(0.0, 0.0)
        h_px = w.f_px * w.bottle_h / f
        cut = int(w._project(f, r, 0.0)[1] - 0.6 * h_px)
        frame = np.ascontiguousarray(np.vstack([frame[cut:], np.repeat(frame[-1:], cut, axis=0)]))
    return cfg, frame


def test_bottle_label_with_cap_out_of_view_is_not_a_slot():
    from main.vision import VisionSystem
    cfg, frame = _label_scene(cap_in_view=False)
    vis = VisionSystem(cfg)
    vis.expect_fn = lambda: "bottle"
    obs = vis.inspect(frame)
    assert obs["markers"] == []
    assert any(b.get("number") == 7 for b in obs["bottles"])


def test_slot_cards_still_detected():
    from main.core.settings import load_config
    from main.hardware.sim import SimWorld
    from main.vision import VisionSystem
    cfg = load_config(overrides={"vision": {"detector": "classical"}})
    w = SimWorld(cfg, n_bottles=1, seed=2)
    w.bottles = {}
    w.x, w.y, w.psi = w.slot_x[5], w.platform_y - 40.0, 0.0
    vis = VisionSystem(cfg)
    for expect in ("bottle", "slot"):
        vis.expect_fn = lambda e=expect: e
        obs = vis.inspect(w.render())
        assert obs["markers"], f"no slot cards found (expect={expect})"
        assert not [b for b in obs["bottles"] if b.get("number") is not None]


# ---- real handwritten set-up (2026-12-07) -----------------------------------------------------------------
def _real(folder):
    import glob
    root = Path(__file__).resolve().parent.parent / "data" / "dataset_real" / folder
    return sorted(glob.glob(str(root / "*.jpg")))


def test_real_bottle_photos_are_bottles_not_slots():
    import cv2, re
    from main.core.settings import load_config
    from main.vision import VisionSystem
    vis = VisionSystem(load_config(overrides={"vision": {"detector": "handwritten"}}))
    assert vis.hand is not None, "output/models/hand_digits.npz missing - run tools/train_handwritten.py"
    correct = 0
    for f in _real("bottles"):
        vis.reset_tracking()
        obs = vis.inspect(cv2.imread(f))
        assert obs["markers"] == [], f"bottle label seen as a slot in {f}"
        correct += int(re.search(r"_n(\d+)", f).group(1)) in [b["number"] for b in obs["bottles"]]
    assert correct >= 0.9 * len(_real("bottles"))


def test_real_slot_photos_are_slots():
    import cv2
    from main.core.settings import load_config
    from main.vision import VisionSystem
    vis = VisionSystem(load_config(overrides={"vision": {"detector": "handwritten"}}))
    seen = 0
    for f in _real("slots"):
        vis.reset_tracking()
        obs = vis.inspect(cv2.imread(f))
        assert not [b for b in obs["bottles"] if b["number"] is not None], f"slot seen as a bottle in {f}"
        seen += bool(obs["markers"])
    assert seen >= 0.9 * len(_real("slots"))


def test_pick_reach_within_limits():
    """Every configured pose is reachable as written (no joint clamped by the limits)."""
    import pytest
    from main.hardware.arm import ArmController, JOINTS
    from main.hardware.pca9685 import NullPCA9685
    from main.core.settings import load_config
    cfg = load_config()
    arm = ArmController(cfg, NullPCA9685())
    arm.step_delay = 0
    for name, pose in cfg["arm"]["poses"].items():
        arm.pose(name)
        assert [arm.angles[j] for j in JOINTS[:len(pose)]] == pytest.approx([float(a) for a in pose], abs=1e-6), name
