"""Tests for the FEF-AI4SD master-spec upgrade: ByteTrack IDs + read-once, object registry, A*, mission states,
AI planner validation, safety rules for the AI source, voice command phrases and the dashboard API.

    python -m pytest -q tests
"""
import glob
import re
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from main.vision.bytetrack import ByteTracker, iou_matrix          # noqa: E402
from main.autonomy.commands import parse_command                       # noqa: E402
from main.core.memory import Memory                                # noqa: E402
from main.autonomy.navigation import Navigator                         # noqa: E402
from main.autonomy.planner import rule_plan, to_controller_action, validate_plan   # noqa: E402
from main.core.registry import ObjectRegistry                      # noqa: E402
from main.core.safety import SafetyGuard                           # noqa: E402
from main.core.settings import load_config                         # noqa: E402


def _det(x, y, w=20, h=20, score=0.9):
    return {"box": [x, y, x + w, y + h], "score": score}


# ---------------------------------------------------------------- ByteTrack
def test_bytetrack_keeps_ids_and_creates_new_ones():
    t = ByteTracker("bottle")
    ids = []
    for k in range(10):                                   # one object drifting right, 3 px per frame
        out = t.update([_det(100 + 3 * k, 50)])
        ids.append(out[0][0].id)
    assert len(set(ids)) == 1
    out = t.update([_det(130, 50), _det(400, 300)])       # a second object appears
    assert len({tr.id for tr, _ in out}) == 2 and ids[0] in {tr.id for tr, _ in out}


def test_bytetrack_low_score_detection_keeps_the_track():
    t = ByteTracker("bottle")
    first = t.update([_det(100, 50)])[0][0].id
    out = t.update([_det(101, 50, score=0.2)])            # faint (partly hidden): ByteTrack's second association
    assert out and out[0][0].id == first
    assert not t.update([_det(102, 50, score=0.05)])      # below the low threshold: ignored, track kept
    assert t.update([_det(103, 50)])[0][0].id == first


def test_iou():
    m = iou_matrix([[0, 0, 10, 10]], [[0, 0, 10, 10], [5, 0, 15, 10], [20, 20, 30, 30]])
    assert m[0, 0] == pytest.approx(1.0) and m[0, 1] == pytest.approx(1 / 3, abs=1e-3) and m[0, 2] == 0


def test_number_is_read_once_per_track_then_only_audited():
    import cv2
    from main.vision import VisionSystem
    files = sorted(glob.glob(str(ROOT / "data/dataset_real/bottles/*_n*.jpg")))
    if not files:
        pytest.skip("data/dataset_real/bottles not present locally")
    f = files[0]
    vis = VisionSystem(load_config())
    want = int(re.search(r"_n(\d+)", f).group(1))
    img = cv2.imread(f)
    vis.reset_tracking()
    reads0 = vis.hand.reads
    for _ in range(40):
        obs = vis.inspect(img)
    b = [x for x in obs["bottles"] if x.get("stable_number") is not None]
    assert b and b[0]["stable_number"] == want
    n_reads = vis.hand.reads - reads0
    # 3 agreeing reads confirm it, then one check read every 10 frames of the track - not 40 reads
    assert n_reads <= 3 + 40 // 10 + 2, n_reads
    assert b[0]["id"] == obs["bottles"][0]["id"]


# ---------------------------------------------------------------- registry
def test_registry_world_position_and_status():
    reg = ObjectRegistry(Memory(":memory:"))
    reg.mem.start_run()
    obs = {"timestamp": time.time(), "markers": [],
           "bottles": [{"id": 4, "stable_number": 2, "number_conf": 0.9, "range_cm_est": 50.0, "bearing_deg": 0.0}]}
    reg.observe(obs, (0.0, 0.0, 90.0))                     # facing +x: the bottle is 50 cm to the right
    o = reg.get("bottle", 2)
    assert o["world_x"] == pytest.approx(50, abs=0.5) and abs(o["world_y"]) < 0.5 and o["track_id"] == 4
    reg.set_status("bottle", 2, "delivered")
    reg.save()
    assert reg.history(reg.mem.run_id)[0]["status"] == "delivered"


def test_registry_slots_project_to_workbench_edges():
    import json, math
    reg = ObjectRegistry(Memory(":memory:"))
    obs = {
        "timestamp": time.time(),
        "bottles": [],
        "markers": [
            {"id": 10, "stable_number": 6, "number_conf": 0.95, "range_cm_est": 85.0, "bearing_deg": 0.0},
            {"id": 11, "stable_number": 26, "number_conf": 0.95, "range_cm_est": 88.0, "bearing_deg": 0.0},
            {"id": 12, "stable_number": 407, "number_conf": 0.95, "range_cm_est": 90.0, "bearing_deg": 0.0},
        ],
    }
    reg.observe(obs, (0.0, 0.0, 0.0))
    wb = json.loads((Path(__file__).resolve().parents[1] / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    by_id = {int(n["id"]): n for n in wb["nodes"]}
    for sid in (6, 26, 407):
        s = reg.get("slot", sid)
        n = by_id[sid]
        assert s["world_x"] == pytest.approx(round(n["x_cm"], 1), abs=0.1)
        assert s["world_y"] == pytest.approx(round(80.0 - n["y_cm"], 1), abs=0.1)
        assert math.hypot(s["world_x"], s["world_y"] - 80.0) >= 20.0


# ---------------------------------------------------------------- A*
def test_astar_goes_around_an_obstacle():
    nav = Navigator(load_config())
    for x in range(-15, 20, 5):                            # a wall 30 cm ahead, 35 cm wide
        nav.mark(x, 30)
    assert nav.path_blocked(0, 60)
    path = nav.plan(0, 60)
    assert path and len(nav.path) >= 3
    for (x, y) in nav.path:                                # every corner keeps clear of the wall
        assert not (-15 - 10 <= x <= 15 + 10 and abs(y - 30) < 10)


def test_astar_reports_no_path_when_enclosed():
    nav = Navigator(load_config())
    for a in range(0, 360, 4):
        import math
        nav.mark(40 * math.sin(math.radians(a)), 40 * math.cos(math.radians(a)))
    assert nav.plan(0, 100) is None


def test_dead_reckoning():
    nav = Navigator(load_config())
    nav.moved("right", deg=90)
    nav.moved("forward", cm=20)
    x, y, h = nav.pose()
    assert x == pytest.approx(20) and y == pytest.approx(0, abs=1e-6) and h == pytest.approx(90)


# ---------------------------------------------------------------- AI planner + safety
def test_planner_rejects_low_level_and_bad_numbers():
    clean, rej = validate_plan([{"action": "drive", "args": {"left": 255}},
                                {"action": "pick_object", "args": {"number": 9}},
                                {"action": "pick_object", "args": {"number": 2}},
                                {"action": "set_mode", "args": {"mode": "turbo"}}], valid_numbers=[1, 2, 3])
    assert [c["action"] for c in clean] == ["pick_object"] and len(rej) == 3
    assert to_controller_action(clean[0]) == {"type": "mission", "op": "start", "targets": [2]}


def test_rule_planner():
    assert rule_plan("please sort bottles 1 and 3")[0] == [{"action": "start_mission", "args": {"targets": [1, 3]}}]
    assert rule_plan("go home")[0][0]["action"] == "return_home"
    assert rule_plan("turn left 90 degrees")[0] == []            # planners never drive


def test_safety_ai_source_is_high_level_only():
    g = SafetyGuard(load_config())
    ctx = {"mode": "auto", "dist_cm": 80, "batt_pct": 80, "comms_ok": True}
    assert not g.validate({"type": "drive", "direction": "forward"}, "ai", ctx).ok
    assert not g.validate({"type": "arm_joint", "joint": "base", "angle": 90}, "ai", ctx).ok
    assert not g.validate({"type": "clear_estop"}, "ai", ctx).ok
    assert g.validate({"type": "mission", "op": "start"}, "ai", ctx).ok
    assert not g.validate({"type": "mission", "op": "self_destruct"}, "ai", ctx).ok
    low = dict(ctx, batt_pct=3)
    assert not g.validate({"type": "mission", "op": "start"}, "ai", low).ok


def test_spec_voice_commands():
    want = {"start mission": ("mission", "start"), "stop mission": ("mission", "stop"),
            "auto mode": ("mode", None), "manual mode": ("mode", None), "pick object": ("pick", None),
            "status report": ("status", None), "return home": ("mission", "return_home"),
            "emergency stop": ("estop", None)}
    for text, (typ, op) in want.items():
        a = parse_command(text)
        assert a["type"] == typ, text
        if op:
            assert a["op"] == op, text


def test_mission_has_spec_states():
    from main.autonomy.mission import STATES
    for s in ("IDLE", "SEARCH", "DETECT", "TRACK", "APPROACH", "ALIGN", "PICK", "TRANSPORT", "DROP", "VERIFY",
              "COMPLETE"):
        assert s in STATES


# ---------------------------------------------------------------- dashboard API (simulated robot)
@pytest.fixture(scope="module")
def sim_robot():
    from main.app import Robot
    cfg = load_config(None, {"web": {"enabled": False, "token": "test-token"}})
    r = Robot(cfg, simulate=True, sim_bottles=2, sim_seed=1, sim_speed=40.0)
    yield r
    r.shutdown()


def test_dashboard_api(sim_robot):
    from main.interface.webapp import create_app
    c = create_app(sim_robot).test_client()
    H = {"X-Token": "test-token"}
    assert c.get("/api/state").status_code == 401
    assert b"FEF-AI4SD BOT CONTROL" in c.get("/").data
    s = c.get("/api/state", headers=H).get_json()
    for k in ("registry", "map", "planner", "voice", "mission", "config"):
        assert k in s
    assert c.post("/api/mode", json={"mode": "manual"}, headers=H).get_json()["ok"]
    r = c.post("/api/servo", json={"joint": "shoulder", "angle": 999}, headers=H).get_json()
    assert r["ok"] and sim_robot.arm.angles["shoulder"] <= 175            # clamped by the validator
    assert c.post("/api/joystick", json={"x": 0, "y": 0.9}, headers=H).get_json()["ok"]
    assert c.post("/api/mode", json={"mode": "auto"}, headers=H).get_json()["ok"]
    r = c.post("/api/joystick", json={"x": 0, "y": 0.9}, headers=H).get_json()
    assert not r["ok"] and "AUTO" in r["reason"]                         # no joystick driving in AUTO
    r = c.post("/api/planner", json={"text": "turn right 90 degrees"}, headers=H).get_json()
    assert r["plan"] == []
    assert c.post("/api/estop", headers=H, json={}).get_json()["ok"]
    assert c.post("/api/mission", json={"op": "start"}, headers=H).get_json()["ok"] is False
    assert c.post("/api/estop/clear", headers=H, json={}).get_json()["ok"]
    assert c.post("/api/mode", json={"mode": "manual"}, headers=H).get_json()["ok"]


def test_return_home_with_astar_detour(sim_robot):
    r = sim_robot
    w = r.world
    r.ctrl.stop()
    w.bottles.clear()
    w.obstacles[:] = [(0.0, -38.0, 9.0)]
    with w.lock:
        w.x, w.y, w.psi = 0.0, -10.0, 180.0
        w.collisions = 0
    r.nav.set_home()
    r.nav.x, r.nav.y, r.nav.heading = 0.0, 50.0, 180.0      # home = 50 cm behind the obstacle
    r.ctrl.request({"type": "mission", "op": "return_home"}, "cli")
    t0 = time.time()
    while time.time() - t0 < 120 and r.mission.state == "RETURN_HOME":
        time.sleep(0.2)
    assert r.mission.state == "IDLE", r.mission.detail
    assert w.collisions == 0
    assert len(r.nav.path) >= 3                               # it went around, not through
    # real (simulated) position: within dead-reckoning drift of home (no ArUco markers; sim adds 4-6 % wheel noise)
    assert (w.x ** 2 + (w.y + 60) ** 2) ** 0.5 < 35
    r.ctrl.request({"type": "mode", "mode": "manual"}, "cli")
