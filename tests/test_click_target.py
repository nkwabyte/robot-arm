"""Click-to-target: selecting objects and places, following them after turns, and the dashboard API."""
import math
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


def _plate_frame(*pts):
    """A picture with green front-row dots drawn at pixel points (the plate's spot map)."""
    import cv2
    f = FRAME.copy()
    for u, v in pts:
        cv2.ellipse(f, (u, v), (14, 7), 0, 0, 360, (60, 170, 80), -1)
    return f


def test_place_snaps_to_the_plates_front_row():
    """Short arm (D43): the destination is always a spot of the plate's first row, the one nearest the click."""
    assert not make(calibrated=False).select("place", 320, 300, obs(), FRAME)["ok"]
    t = make()
    r = t.select("place", 320, 300, obs(), FRAME)
    assert not r["ok"] and "plate" in r["reason"]                  # no dots and no plate in view
    f = _plate_frame((220, 330), (420, 330), (240, 250), (400, 250))   # front row (near) and the row behind it
    r = t.select("place", 410, 300, obs(), f)
    assert r["ok"] and t.place["kind"] == "row_spot"
    x, y = t.to_arm(t.place["world"])
    near = t.plate.to_plate(420, 330)
    assert abs(x - near[0]) < 0.6 and abs(y - near[1]) < 0.6 and x > 0   # the right-hand dot of the near row
    v = dict(bottle(4, 420), box=[408, 300, 432, 331])             # a vial standing on that spot
    assert not t.select("place", 410, 300, obs([v]), f)["ok"]


def test_a_selected_object_is_a_fixed_point_that_is_never_lost():
    """'lost sight of the target' ended click tasks: now the click fixes the object's desk position in odometry."""
    t = make()
    t.select("pick", 400, 260, obs([bottle(7, 400, 2)]), FRAME)
    assert t.pick.get("world") is not None
    x0, y0 = t.to_arm(t.pick["world"])
    t.nav.moved("forward", cm=10.0)
    t.update(obs(), FRAME)                                         # not seen in this frame
    x1, y1 = t.to_arm(t.pick["world"])
    assert abs(x1 - x0) < 0.01 and abs((y0 - y1) - 10.0) < 0.01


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
        r_ = c.post("/api/click", json={"stage": "place", "x": 320, "y": 400}, headers=H_).get_json()
        assert not r_["ok"]                       # the 2D simulator draws no raised plate: no front-row spot to snap to
        s = c.get("/api/state", headers=H_).get_json()["click"]
        assert s["pick"] and s["place"] is None
        assert c.post("/api/click", json={"clear": "all"}, headers=H_).get_json()["ok"]
        assert c.get("/api/state", headers=H_).get_json()["click"]["pick"] is None
    finally:
        r.shutdown()


def test_front_row_vials_are_set_down_in_front_of_their_dot():
    """D44: the short arm holds a vial upright only at its vertical reach, so it is set down place_in_cm from the
    plate edge, (row_in - place_in) cm in front of its dot, toward the robot."""
    t = make()
    t.plate.p2w = t.p2w                                    # (make() sets the calibration after construction)
    f = _plate_frame((220, 330), (420, 330))
    spots = t.plate.first_row(f)
    assert len(spots) == 2
    back = t.plate.place_offset_cm()
    assert back == pytest.approx(10.8 - 6.5)
    for sp in spots:
        (x, y), (px, py) = sp["xy"], sp["place"]
        assert math.hypot(x - px, y - py) == pytest.approx(back, abs=0.2) and py < y


def test_one_click_flow_picks_a_vial_and_places_on_the_plate():
    """Dashboard: no SELECT buttons - a click on a vial is the object, a click on the plate is the place."""
    t = make()
    f = _plate_frame((220, 230), (420, 230))
    o = obs([bottle(7, 300, 2)])                                   # box 290-310 x 240-280
    r = t.select("auto", 300, 260, o, f)
    assert r["ok"] and t.pick["kind"] == "bottle" and t.pick["number"] == 2 and t.place is None
    r = t.select("auto", 410, 222, o, f)                           # just beside a front-row dot: on the plate
    assert r["ok"] and t.place["kind"] == "row_spot" and t.pick["number"] == 2
    r = t.select("auto", 100, 460, o, f)                           # bare desk in front of the plate
    assert not r["ok"] and t.place is not None and t.pick["number"] == 2
