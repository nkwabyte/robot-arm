"""Target reachability: the mission picks vials it can drive up to, and gives up on a refused detour at once.

Webots world: 12 vials in a 4 x 3 grid 25 cm apart (22 cm gaps); the robot is 21.4 cm wide. A back-row vial cannot
be reached through the front row: before this fix the mission chose it, the keep-out refused the drive, and the
A* detour retried the same refused turn every ~70 ms until the 60 s approach timeout.
"""
import time
from types import SimpleNamespace

import pytest

from main.autonomy.keepout import VialKeepOut
from main.autonomy.mission import Mission
from main.core.settings import load_config

# Webots vial axes (cm), numbered left to right, front row first; the robot starts at (0, 45) facing +y
GRID = {n: (x, y) for n, (x, y) in enumerate(((x, y) for y in (120, 145, 170) for x in (-37.5, -12.5, 12.5, 37.5)), 1)}
START = (0.0, 45.0, 0.0)


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def grid_keepout(cfg, numbers=GRID):
    ko = VialKeepOut(cfg)
    for n in numbers:
        x, y = GRID[n]
        ko.vials.append({"x": x, "y": y, "hits": 5, "seen_t": 1e18, "miss": 0})
    return ko


def test_back_row_is_blocked_by_the_front_row(cfg):
    ko = grid_keepout(cfg)
    stop = float(cfg["mission"]["pick_distance_cm"])
    reachable = {n for n in GRID if ko.reach_blocker(START, GRID[n], stop) is None}
    assert reachable == {1, 2, 3, 4}
    # vial 6 (-12.5, 145) is behind vial 2 (-12.5, 120): 75 cm ahead of the robot, dead on the path
    assert ko.reach_blocker(START, GRID[6], stop) == (-12.5, 75.0)


def test_back_row_opens_up_once_the_front_vial_is_picked(cfg):
    ko = grid_keepout(cfg, [n for n in GRID if n != 2])
    stop = float(cfg["mission"]["pick_distance_cm"])
    # vial 6 behind the picked vial 2 is clear now: vials 1 and 3 are 28 and 22 cm from its line
    assert ko.reach_blocker(START, GRID[6], stop) is None
    assert ko.reach_blocker(START, GRID[7], stop) is not None          # vial 3 is still in front of vial 7


def test_a_vial_just_beside_the_path_blocks_and_one_clear_of_it_does_not(cfg):
    stop = float(cfg["mission"]["pick_distance_cm"])
    ko = VialKeepOut(cfg)
    need = ko.c["half_width_cm"] + ko.r + ko.c["clearance_cm"]          # 15.1 cm from the path's centre line
    for off, blocked in ((need - 0.5, True), (need + 0.5, False)):
        ko.vials = [{"x": off, "y": 40.0, "hits": 5, "seen_t": 1e18, "miss": 0}]
        assert (ko.reach_blocker((0, 0, 0), (0.0, 80.0), stop) is not None) is blocked, off
    ko.vials = [{"x": 0.0, "y": 95.0, "hits": 5, "seen_t": 1e18, "miss": 0}]   # behind the target: not in the way
    assert ko.reach_blocker((0, 0, 0), (0.0, 80.0), stop) is None


# ------------------------------------------------------------------ mission
class _Ctrl:
    """Just enough RobotController for the mission's search / detour code."""

    def __init__(self, cfg, reply):
        self.cfg, self.reply, self.said, self.requests = cfg, reply, [], []
        self.keepout = VialKeepOut(cfg)
        self.sensors = {"dist_cm": None}
        self.link = SimpleNamespace(simulated=True, status=lambda: {})
        self.memory = SimpleNamespace(event=lambda *a, **k: None)
        self.p2w = None
        self.mode = "auto"

    def say(self, msg, level="info"):
        self.said.append(msg)

    def emit(self, *a):
        pass

    def request(self, action, source):
        self.requests.append(action)
        r = self.reply(action)
        if str(r.get("reason", "")).startswith("obstacle: vial keep-out"):
            self.keepout.last_refusal = {"t": time.time(), "direction": action["direction"], "vial_robot_cm": [0, 30]}
        return r


def _mission(cfg, ctrl):
    mem = SimpleNamespace(event=lambda *a, **k: None, set_bottle=lambda *a, **k: None)
    nav = SimpleNamespace(pose=lambda: START, steer=lambda pose, wx, wy: (40.0, 30.0))
    m = Mission(cfg, ctrl, SimpleNamespace(frame=None), mem, nav=nav)
    m.state = "SEARCH"
    return m


def _bottle(n, rng, bearing=0.0):
    return {"stable_number": n, "id": 100 + n, "range_cm_est": rng, "bearing_deg": bearing, "box": [0, 0, 1, 1]}


def test_search_skips_a_blocked_vial_for_a_reachable_one(cfg):
    ctrl = _Ctrl(cfg, lambda a: {"ok": True, "reason": "time"})
    m = _mission(cfg, ctrl)
    m._reach_blocked = lambda b: "another vial is in the way" if b["stable_number"] == 5 else None
    m._s_search({"bottles": [_bottle(5, 80.0), _bottle(1, 95.0, -25.0)]})
    assert m.target == 1 and m.state == "TRACK"
    assert m.blocked == {5: "another vial is in the way"}
    assert any("Bottle 5 is behind other vials" in s for s in ctrl.said)


def test_target_that_turns_out_blocked_is_deferred_not_failed(cfg):
    ctrl = _Ctrl(cfg, lambda a: {"ok": True, "reason": "time"})
    m = _mission(cfg, ctrl)
    m.target, m.state = 5, "TRACK"
    m._reach_blocked = lambda b: "another vial is in the way"
    m._s_track({"bottles": [_bottle(5, 80.0)]})
    assert m.state == "SEARCH" and m.target is None
    assert 5 in m.blocked and 5 not in m.failed
    assert not ctrl.requests                                      # nothing was driven toward it


def test_refused_detour_turn_is_not_retried_every_tick(cfg):
    refused = lambda a: {"ok": False, "reason": "obstacle: vial keep-out - vial 3 cm right, 20 cm ahead"}
    ctrl = _Ctrl(cfg, refused)
    m = _mission(cfg, ctrl)
    m.target, m.state, m.detour = 5, "APPROACH", [(30.0, 80.0), (10.0, 120.0)]
    m._s_approach({"bottles": []})
    assert len(ctrl.requests) == 1                                 # one turn asked for, refused
    assert m.detour == [] and m.state == "SEARCH" and m.target is None
    assert 5 in m.blocked and 5 not in m.failed


def test_failed_detour_turn_counts_an_attempt(cfg):
    ctrl = _Ctrl(cfg, lambda a: {"ok": False, "reason": "timeout"})
    m = _mission(cfg, ctrl)
    m.target, m.state = 7, "APPROACH"
    for _ in range(int(cfg["mission"]["max_attempts_per_bottle"])):
        m.detour = [(30.0, 80.0)]
        m.state = "APPROACH"
        m._s_approach({"bottles": []})
    assert 7 in m.failed and m.detour == []


def test_candidate_that_needs_a_refused_turn_is_dropped_at_once(cfg):
    # Webots: DETECT asked for the same refused right turn every ~70 ms until its 60 s timeout
    ctrl = _Ctrl(cfg, lambda a: {"ok": False, "reason": "obstacle: vial keep-out - vial 13 cm left, 23 cm ahead"})
    m = _mission(cfg, ctrl)
    m.state, m.target_track = "DETECT", 130
    b = {"id": 130, "stable_number": None, "range_cm_est": 28.0, "bearing_deg": 25.0, "box": [0, 0, 1, 1]}
    m._s_detect({"bottles": [b]})
    assert len(ctrl.requests) == 1 and m.state == "SEARCH" and 130 in m.ignored


# ------------------------------------------------------------------ final approach below the camera view
def _final_mission(cfg, target_y, reply=lambda a: {"ok": True, "reason": "time"}):
    ctrl = _Ctrl(cfg, reply)
    ctrl._pose_point = lambda pose: (0.0, 13.4)
    ctrl.guard = SimpleNamespace(validate=lambda a, src, ctx: SimpleNamespace(ok=True, action=dict(a, speed=150)))
    ctrl.ctx = lambda: {}
    drives = []
    ctrl.drive = lambda d, ms, sp, approach=False, stop_limit_cm=None: drives.append((d, ms)) or reply({"direction": d})
    m = _mission(cfg, ctrl)
    m.nav = SimpleNamespace(pose=lambda: (0.0, 0.0, 0.0))
    m.state, m.target, m.last_range = "APPROACH", 2, 18.0
    m.target_odom = (2, (0.5, target_y), time.time())
    return m, drives


def test_final_approach_drives_the_last_cm_on_the_mapped_position(cfg):
    # Webots: the vial left the frame ~5 cm before the grasp point and the sonar did not echo off it
    m, drives = _final_mission(cfg, 19.6 + 5.0)
    m._s_approach({"bottles": []})
    assert m.state == "ALIGN" and len(drives) == 1 and drives[0][0] == "forward"
    cm = drives[0][1] / 1000.0 * cfg["drive"]["forward_cm_per_s"]
    assert 4.5 < cm < 5.5
    m.target_odom = (2, (0.5, 19.6 + 0.5), time.time())          # within 1 cm of the grasp point: pick
    m._s_approach({"bottles": []})
    assert m.state == "PICK"


def test_final_approach_refuses_when_not_lined_up_or_stale(cfg):
    m, drives = _final_mission(cfg, 24.0)
    m.target_odom = (2, (3.5, 24.0), time.time())                 # 3.5 cm sideways: not blind
    m._s_approach({"bottles": []})
    assert not drives and m.state == "APPROACH"
    m.target_odom = (2, (0.5, 24.0), time.time() - 60)            # last sighting a minute old
    m._s_approach({"bottles": []})
    assert not drives


def test_final_approach_stopped_by_the_keepout_does_not_push_on(cfg):
    refused = lambda a: {"ok": False, "reason": "obstacle: vial keep-out - vial 0 cm right, 21 cm ahead"}
    m, drives = _final_mission(cfg, 24.0, reply=refused)
    m._s_approach({"bottles": []})
    assert len(drives) == 1 and m.state == "TRACK" and m.target_odom is None and m.attempts[2] == 1


# ------------------------------------------------------------------ setting a vial down when the slot is not found
def _holding_mission(cfg, vial_xy=None):
    ctrl = _Ctrl(cfg, lambda a: {"ok": True, "reason": "placed"})
    ctrl._pose_point = lambda pose: (0.0, 13.4)
    ctrl.stop = lambda: None
    if vial_xy is not None:                     # odometry frame; the robot sits at START facing +y
        ctrl.keepout.vials.append({"x": vial_xy[0], "y": vial_xy[1], "hits": 5, "seen_t": 1e18, "miss": 0})
    m = _mission(cfg, ctrl)
    m.target, m.state = 2, "TRANSPORT"
    return m, ctrl


def test_set_down_goes_on_the_desk_at_the_pick_spot(cfg):
    # Webots: the bare "drop" used the raised-plate place poses and the vial fell 1.8 cm onto the desk
    m, ctrl = _holding_mission(cfg)
    m._drop_failed("platform slot 2 not found")
    drop = [r for r in ctrl.requests if r["type"] == "drop"]
    assert drop == [{"type": "drop", "platform": None, "target_xy": [0.0, 13.4], "surface_z_cm": 0.0}]
    assert m.state == "SEARCH" and 2 in m.failed


def test_set_down_spot_taken_by_another_vial_pauses_holding_it(cfg):
    spot_y = START[1] + 13.4 + 6.2                                  # the arm's reach point in odometry
    m, ctrl = _holding_mission(cfg, vial_xy=(3.0, spot_y))
    m._drop_failed("platform slot 2 not found")
    assert not [r for r in ctrl.requests if r["type"] == "drop"]
    assert m.state == "PAUSED" and "holding bottle 2" in m.detail
