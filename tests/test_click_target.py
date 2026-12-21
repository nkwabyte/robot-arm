"""Click-to-target: selecting objects and places, following them after turns, and the dashboard API."""
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from main.hardware.ik import PixelToWorld          # noqa: E402
from main.autonomy.navigation import Navigator     # noqa: E402
from main.core.settings import load_config     # noqa: E402
from main.vision.targeting import ClickTargeting, grabcut_box  # noqa: E402

W, H = 640, 480
FPX = (W / 2) / np.tan(np.radians(30))


def make(calibrated=True):
    cfg = load_config()
    t = ClickTargeting(cfg, Navigator(cfg), lambda w: FPX)
    t.p2w = PixelToWorld.fit([[120, 420], [520, 420], [430, 180], [210, 180]], [[-10, 15], [10, 15], [10, 35], [-10, 35]]) \
        if calibrated else None
    return t


def bottle(i, x, number=None, size=20):
    return {"id": i, "box": [x - size // 2, 240, x + size // 2, 240 + 2 * size], "stable_number": number,
            "bearing_deg": float(np.degrees(np.arctan2(x - W / 2, FPX))), "range_cm_est": 40.0}


def obs(bottles=(), markers=()):
    return {"bottles": list(bottles), "markers": list(markers), "timestamp": time.time()}


FRAME = np.full((H, W, 3), 160, np.uint8)


def test_click_on_a_bottle_selects_its_track():
    t = make()
    r = t.select("pick", 400, 260, obs([bottle(7, 400, 2)]), FRAME)
    assert r["ok"] and t.pick["kind"] == "bottle" and t.pick["track_id"] == 7 and t.pick["number"] == 2


def test_click_handles_none_label_box():
    t = make()
    b_none = dict(bottle(9, 400, 3), label_box=None)
    # Clicking inside bottle box with label_box=None selects the bottle track
    r = t.select("pick", 400, 260, obs([b_none]), FRAME)
    assert r["ok"] and t.pick["kind"] == "bottle" and t.pick["track_id"] == 9
    # Clicking elsewhere with a label_box=None bottle present falls back to generic object tracker
    f = FRAME.copy()
    f[200:260, 100:140] = (30, 60, 200)
    r = t.select("pick", 120, 230, obs([b_none]), f)
    assert r["ok"] and t.pick["kind"] == "object"
    # Clicking inside a valid label_box outside box selects that bottle track
    b_lab = dict(bottle(10, 400, 4), label_box=[480, 200, 520, 240])
    r = t.select("pick", 500, 220, obs([b_lab]), FRAME)
    assert r["ok"] and t.pick["kind"] == "bottle" and t.pick["track_id"] == 10


def test_click_elsewhere_starts_a_generic_tracker():
    t = make()
    f = FRAME.copy()
    f[200:260, 300:340] = (30, 60, 200)                   # a red block on the floor
    r = t.select("pick", 320, 230, obs(), f)
    assert r["ok"] and t.pick["kind"] == "object" and "tracker" in t.pick
    b = grabcut_box(f, 320, 230)
    assert b[0] <= 320 <= b[2] and b[1] <= 230 <= b[3]


def test_floor_place_needs_calibration():
    assert not make(calibrated=False).select("place", 320, 300, obs(), FRAME)["ok"]
    t = make()
    r = t.select("place", 320, 300, obs(), FRAME)
    assert r["ok"] and t.place["kind"] == "floor"
    turn, dist = t.floor_target()
    assert abs(turn) < 3 and 15 < dist < 35


def test_target_is_found_again_after_the_robot_turns():
    t = make()
    t.select("pick", 420, 260, obs([bottle(3, 420)]), FRAME)   # unread bottle, ~9 deg right
    t.nav.moved("right", deg=9.0)                               # robot turns toward it
    o = obs([bottle(11, 322)])                                  # new track ID, now near the centre
    t.update(o, FRAME)
    assert o["click"]["pick"]["lost"] == 0 and t.pick["track_id"] == 11


def test_a_different_object_is_not_taken_after_a_turn():
    t = make()
    t.select("pick", 420, 260, obs([bottle(3, 420)]), FRAME)
    t.nav.moved("right", deg=9.0)
    o = obs([bottle(12, 520)])                                  # wrong direction
    t.update(o, FRAME)
    assert o["click"]["pick"]["lost"] == 1
    o = obs([bottle(13, 322, size=60)])                         # right direction, 3x the size: not the same
    t.update(o, FRAME)
    assert o["click"]["pick"]["lost"] == 2


def test_slot_keeps_its_number():
    t = make()
    m6 = {"id": 5, "box": [300, 200, 340, 240], "stable_number": 6, "bearing_deg": 0.0, "range_cm_est": 50.0}
    t.select("place", 320, 220, obs(markers=[m6]), FRAME)
    m7 = dict(m6, stable_number=7)                              # the ID jumped to the neighbouring card
    o = obs(markers=[m7])
    t.update(o, FRAME)
    assert o["click"]["place"]["number"] == 6 and o["click"]["place"]["lost"] == 1


def test_click_api_and_go(tmp_path):
    from main.app import Robot
    from main.interface.webapp import create_app
    cfg = load_config(None, {"web": {"enabled": False, "token": "tok"}})
    r = Robot(cfg, simulate=True, sim_bottles=1, sim_seed=4, sim_speed=40.0)
    try:
        c = create_app(r).test_client()
        H_ = {"X-Token": "tok"}
        assert c.post("/api/mission", json={"op": "click"}, headers=H_).get_json()["ok"] is False   # nothing selected
        time.sleep(1.0)
        assert c.post("/api/click", json={"stage": "pick", "x": 320, "y": 300}, headers=H_).get_json()["ok"]
        assert c.post("/api/click", json={"stage": "place", "x": 320, "y": 400}, headers=H_).get_json()["ok"]
        s = c.get("/api/state", headers=H_).get_json()["click"]
        assert s["pick"] and s["place"]["kind"] == "floor"
        assert c.post("/api/click", json={"clear": "all"}, headers=H_).get_json()["ok"]
        assert c.get("/api/state", headers=H_).get_json()["click"]["pick"] is None
    finally:
        r.shutdown()
