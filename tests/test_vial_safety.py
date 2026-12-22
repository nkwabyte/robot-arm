"""Vial safety guards: the drive keep-out (keepout.py) and the wrist-camera grasp check (grasp_check.py)."""
import math

import cv2
import numpy as np
import pytest

from main.autonomy.grasp_check import GraspCheck, find_cap, grasp_check_config
from main.autonomy.keepout import VialKeepOut
from main.core.settings import load_config, turn_deg, turn_ms
from main.hardware.ik import ArmIK, PixelToWorld, Unreachable


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def ko_with(cfg, *robot_xy):
    """Keep-out with confirmed vials at chassis-frame points, robot at the odometry origin facing +y."""
    ko = VialKeepOut(cfg)
    for x, y in robot_xy:
        ko.vials.append({"x": x, "y": y, "hits": 5, "seen_t": 1e18, "miss": 0})
    return ko


def cm(cfg, ms, direction="forward"):
    d = cfg["drive"]
    return d["forward_cm_per_s"] * ms / 1000.0 if direction in ("forward", "back") else turn_deg(d, ms)



def _needs(cfg, joint):
    """Long-arm tests (D37-D40): the short arm is back in config.json (D43), so they only run on a config that has
    the joint (wrist / extend / upper_extend). The code they cover is still in main/hardware/ik.py."""
    if joint not in cfg["arm"]["channels"]:
        pytest.skip(f"short arm: no '{joint}' joint in config.json (D43)")

def test_vial_ahead_shortens_the_drive(cfg):
    ko = ko_with(cfg, (0.0, 40.0))
    ok, ms, why = ko.check("forward", 3000, cfg["drive"]["speed"], (0, 0, 0))
    assert ok and ms < 3000 and "shortened" in why
    front_after = 10.7 + cm(cfg, ms) + ko.c["overrun_cm"]
    assert 40.0 - 1.4 - front_after >= ko.c["clearance_cm"] - 0.3     # stops a clearance short, even after coasting


def test_off_centre_vial_the_sonar_misses_is_caught(cfg):
    # the Webots stress test: the HC-SR04 missed vials 3-12 cm off the centre line
    for side in (3.0, 6.0, 9.0, 12.0):
        ko = ko_with(cfg, (side, 14.0))
        ok, ms, _ = ko.check("forward", 1500, cfg["drive"]["speed"], (0, 0, 0))
        assert not ok or cm(cfg, ms) < 0.5, side


def test_vial_beside_the_robot_blocks_a_turn_but_not_straight_driving(cfg):
    ko = ko_with(cfg, (16.0, 0.0))                     # the chassis corners sweep a 15.1 cm circle
    # the corner comes within 1.4 + 3 cm of the vial's axis after acos((10.7 + 4.4) / 16) = 19.3 deg
    for d in ("right", "left"):
        ok, ms, _ = ko.check(d, 1000, cfg["drive"]["turn_speed"], (0, 0, 0))
        assert not ok or cm(cfg, ms, d) + ko.c["overrun_deg"] <= 19.5, d
    assert ko.check("forward", 1000, cfg["drive"]["speed"], (0, 0, 0)) == (True, 1000, "")


def test_inside_the_clearance_only_moving_away_is_allowed(cfg):
    ko = ko_with(cfg, (0.0, 10.7 + 1.4 + 1.0))         # 1 cm in front of the bumper
    assert not ko.check("forward", 300, cfg["drive"]["speed"], (0, 0, 0))[0]
    assert ko.check("back", 500, cfg["drive"]["speed"], (0, 0, 0))[0]


def test_approaching_the_pick_target_stops_at_the_clearance(cfg):
    y = 10.7 + 1.4 + 6.8                                # where the arm grasps: 6.8 cm ahead of the bumper
    ko = ko_with(cfg, (0.0, y + 2.0))                   # 2 cm farther: the last approach pulse
    ok, ms, _ = ko.check("forward", 400, cfg["drive"]["speed"], (0, 0, 0), approach=True)
    assert ok and ms > 0
    assert 8.8 - cm(cfg, ms) - ko.c["overrun_cm"] >= ko.c["clearance_cm"] - 0.3


def test_turning_robot_frame_is_right(cfg):
    # a vial ahead-left: turning right moves the robot's left side toward... nothing; the right turn is free
    ko = ko_with(cfg, (-14.0, 10.0))
    assert not ko.check("left", 1000, cfg["drive"]["turn_speed"], (0, 0, 0))[0]
    ok, ms, _ = ko.check("right", 300, cfg["drive"]["turn_speed"], (0, 0, 0))
    assert ok


def _p2w_identity():
    """Pixel (u, v) -> arm frame (u/10 - 32, 100 - v/10) cm: a fake floor homography."""
    pixels = [[0, 0], [640, 0], [640, 480], [0, 480]]
    world = [[(u / 10) - 32, 100 - v / 10] for u, v in pixels]
    return PixelToWorld.fit(pixels, world)


def test_map_needs_two_sightings_and_forgets_picked_vials(cfg):
    ko = VialKeepOut(cfg)
    p2w = _p2w_identity()
    obs = {"bottles": [{"box": [310, 400, 330, 480]}]}  # bottom-centre (320, 480) -> arm (0, 52) cm
    ko.observe(obs, (0.0, 0.0, 0.0), p2w)
    assert ko.snapshot() == []                          # one sighting is not enough
    ko.observe(obs, (0.0, 0.0, 0.0), p2w)
    snap = ko.snapshot((0.0, 0.0, 0.0))
    assert len(snap) == 1
    x, y = snap[0]["robot_cm"]
    assert abs(x) < 0.1 and abs(y - (52 + 1.4 + 6.2)) < 0.1   # vial axis, chassis frame
    ko.picked((0.0, 0.0, 0.0), (0.0, 52 + 1.4))
    assert ko.snapshot() == []


def test_map_is_kept_in_odometry_frame(cfg):
    ko = ko_with(cfg, (0.0, 30.0))
    # after turning right 90 deg the vial that was ahead is on the robot's left
    snap = ko.snapshot((0.0, 0.0, 90.0))
    x, y = snap[0]["robot_cm"]
    assert x == pytest.approx(-30.0, abs=0.1) and y == pytest.approx(0.0, abs=0.1)


# ---------------------------------------------------------------------- grasp check
def test_find_cap_on_a_synthetic_frame():
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.circle(img, (350, 220), 42, (30, 30, 30), -1)
    cv2.rectangle(img, (100, 440), (540, 479), (20, 20, 20), -1)   # dark chassis strip at the bottom
    u, v, r = find_cap(img, 42)
    assert abs(u - 350) < 1.5 and abs(v - 220) < 1.5 and abs(r - 42) < 3
    assert find_cap(np.full((480, 640, 3), 120, np.uint8), 42) is None


class FakeArm:
    gripper_open, gripper_closed = 35.0, 100.0

    def __init__(self):
        self.moves = []

    def move_to(self, pose):
        self.moves.append(dict(pose))
        return True


def render_from(cfg, ik, pose, vial_xy, gc):
    """What the wrist camera sees in look pose `pose` with a vial at arm-frame vial_xy."""
    k = ik.k
    yaw = math.radians(ik._geo("base", pose["base"]))
    q1 = math.radians(ik._geo("shoulder", pose["shoulder"]))
    r = k["shoulder_fwd_cm"] + k["upper_arm_cm"] * math.cos(q1) + gc["camera_fwd_cm"]
    cx, cy = r * math.sin(yaw), r * math.cos(yaw)
    z = k["base_height_cm"] + k["upper_arm_cm"] * math.sin(q1) - gc["camera_down_cm"] - gc["cap_top_cm"]
    f = 320 / math.tan(math.radians(gc["hfov_deg"]) / 2)
    dx, dy = vial_xy[0] - cx, vial_xy[1] - cy
    right = dx * math.cos(yaw) - dy * math.sin(yaw)
    out = dx * math.sin(yaw) + dy * math.cos(yaw)
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.circle(img, (int(round(320 + right * f / z)), int(round(240 - out * f / z))),
               int(round(gc["cap_radius_cm"] * f / z)), (30, 30, 30), -1)
    return img


@pytest.mark.parametrize("vial", [(0.0, 13.4), (0.8, 13.0), (-1.2, 14.5), (4.0, 12.0)])
def test_grasp_check_centres_on_the_cap(cfg, vial):
    ik, arm, gc = ArmIK(cfg), FakeArm(), grasp_check_config(cfg)
    check = GraspCheck(cfg, ik, arm, lambda: render_from(cfg, ik, arm.moves[-1], vial, gc))
    aim = (vial[0] - 0.9, vial[1] + 0.7)               # the app's estimate is off by ~1.1 cm
    ok, (x, y), why = check.centre(*aim)
    assert ok, why
    assert math.hypot(x - vial[0], y - vial[1]) <= gc["tolerance_cm"] + 0.1
    assert all(m["gripper"] == arm.gripper_open for m in arm.moves)   # only looks; never closes


def test_grasp_check_gives_up_without_a_cap_or_far_off(cfg):
    ik, arm, gc = ArmIK(cfg), FakeArm(), grasp_check_config(cfg)
    blank = GraspCheck(cfg, ik, arm, lambda: np.full((480, 640, 3), 120, np.uint8))
    ok, _, why = blank.centre(0.0, 13.4)
    assert not ok and "not seen" in why
    far = GraspCheck(cfg, ik, arm, lambda: render_from(cfg, ik, arm.moves[-1], (0.0, 17.0), gc))
    ok, _, why = far.centre(0.0, 13.4)
    assert not ok and "expected" in why


def test_pick_is_refused_without_the_wrist_camera(cfg):
    from main.app import Robot
    robot = Robot(load_config(), simulate=True, sim_bottles=0)
    try:
        robot.ctrl.link.simulated = False                # as on the real robot
        robot.ctrl.grab_wrist = None
        r = robot.ctrl.do_pick(1, target_xy=(0.0, 13.4))
        assert not r["ok"] and "wrist camera" in r["reason"]
        assert robot.ctrl.holding is None
    finally:
        robot.ctrl.link.simulated = True
        robot.shutdown()


def test_short_arm_never_releases_a_vial_tilted(cfg):
    """No wrist (D43): the vial is upright only with the forearm hanging straight down - ~12.5 cm ahead of the base
    at plate height. Farther out the release pose tilts it (20 deg at 18 cm in Webots), so the place is refused and
    the vial stays in the gripper."""
    from main.app import Robot
    robot = Robot(load_config(), simulate=True, sim_bottles=0)
    try:
        assert not robot.ctrl.ik.has_wrist
        robot.ctrl.holding = 3
        r = robot.ctrl.do_place(None, target_xy=(0.0, 18.0), surface_z_cm=5.5)
        assert not r["ok"] and "upright" in r["reason"] and robot.ctrl.holding == 3
        z = float(robot.ctrl.ik.k["grasp_z_cm"]) + 5.5 + 0.5
        upright = robot.ctrl.ik.vertical_reach(z)
        assert robot.ctrl._vial_tilt(robot.ctrl.ik.inverse(0.0, upright, z)) < 1.0
    finally:
        robot.shutdown()


def test_vertical_reach_is_where_the_forearm_hangs_straight_down(cfg):
    import copy
    c = copy.deepcopy(cfg)
    c["arm"]["limits"].pop("wrist", None)              # an arm without a wrist joint
    c["arm"]["limits"].pop("extend", None)             # ... and with a fixed-length forearm
    ik = ArmIK(c)
    z = float(ik.k["grasp_z_cm"])
    r = ik.vertical_reach(z)
    a = ik.inverse(0.0, r, z)
    q1, q2 = ik._geo("shoulder", a["shoulder"]), ik._geo("elbow", a["elbow"])
    assert q1 - q2 == pytest.approx(-90.0, abs=0.3)


def test_wrist_keeps_the_vial_upright_at_every_reach(cfg):
    """D38: with the wrist the gripper hangs straight down wherever the arm picks, carries or places."""
    _needs(cfg, "wrist")
    ik = ArmIK(cfg)
    assert ik.has_wrist and ik.vertical_reach(3.2) is None
    z_place = float(ik.k["grasp_z_cm"]) + float(ik.k["place_z_cm"]) + 0.5
    for y, z in [(13.4, 3.2), (23.8, 25.0), (20.0, z_place), (50.0, z_place), (81.0, z_place), (81.0, 25.0)]:
        a = ik.inverse(0.0, y, z)
        q1, q2, w = (ik._geo(j, a[j]) for j in ("shoulder", "elbow", "wrist"))
        assert (q1 - q2) + w == pytest.approx(0.0, abs=0.15)          # gripper elevation -90 deg (0.1 deg servo steps)
        assert ik.forward(a) == pytest.approx((0.0, y, z), abs=0.1)              # 0.1 deg servo rounding


def test_turn_clearance_allows_for_pivot_drift(cfg):
    # the AUTO-run knock: vial 17 cm from the centre, beside the robot. Corner radius 15.1 + vial 1.4 leaves
    # less than clearance + drift, so a full turn must not be allowed
    ko = ko_with(cfg, (-16.0, 6.0))
    ok, ms, _ = ko.check("right", 1500, cfg["drive"]["turn_speed"], (0, 0, 0))
    assert not ok or cm(cfg, ms, "right") < 90.0


def test_auto_pulse_waits_for_a_fresh_map_frame(cfg):
    import time
    from main.app import Robot
    robot = Robot(load_config(), simulate=True, sim_bottles=0)
    try:
        ctrl = robot.ctrl
        ctrl.mode = "auto"
        ctrl.keepout.observe = lambda *a, **k: None           # stop the simulated camera feeding the map
        ctrl.keepout.c["map_fresh_s"] = 0.3
        ctrl.keepout.last_obs_t = time.time() - 5.0          # the camera has fed the map, but not since the stop
        ctrl.keepout.obs_times = [ctrl.keepout.last_obs_t]
        ctrl.last_motion_end = time.time() - 1.0
        r = ctrl.drive("forward", 200, cfg["drive"]["speed"])
        assert not r["ok"] and "vial map" in r["reason"]
        ctrl.keepout.obs_times.append(time.time())           # one fresh frame is not enough (a new vial needs two)
        assert not ctrl.drive("forward", 200, cfg["drive"]["speed"])["ok"]
        ctrl.keepout.obs_times.append(time.time())           # two fresh frames: the pulse may go
        assert ctrl.drive("forward", 200, cfg["drive"]["speed"])["ok"]
    finally:
        robot.shutdown()


def test_turn_model_loses_the_motor_start_up(cfg):
    d = cfg["drive"]
    assert turn_deg(d, 1000) == pytest.approx(d["turn_deg_per_s"])          # 1 s pulse: the calibrated rate
    assert turn_deg(d, 352) == pytest.approx(25.1, abs=0.3)                 # Webots: 20-30 deg, mean 25.2
    assert turn_ms(d, turn_deg(d, 640)) == pytest.approx(640)


def test_unseen_vials_grow_uncertain_with_turning(cfg):
    # dead reckoning only: a remembered vial beside the robot may be anywhere within the heading error
    ko = ko_with(cfg, (-22.0, 0.0))                        # 22 cm left: beside the flat side, a short turn is clear
    assert ko.check("right", 300, cfg["drive"]["turn_speed"], (0, 0, 0))[0]
    for _ in range(6):                                     # six 30 deg scan pulses without seeing it again
        ko.moved((0, 0, 0), "right", 30.0)
    # 10 deg floor after the first pulse + 10 % of the other 150 deg; the pivot wobble is capped at 8 cm
    assert ko.vials[0]["ua"] == pytest.approx(25.0) and ko.vials[0]["ur"] == pytest.approx(1.5 + 8.0)
    ok, ms, _ = ko.check("right", 300, cfg["drive"]["turn_speed"], (0, 0, 0))
    assert not ok or ms < 300
    # heading error alone cannot bring a far vial into the pivot circle
    far = ko_with(cfg, (0.0, -60.0))
    for _ in range(12):
        far.moved((0, 0, 0), "right", 30.0)
    assert far.check("right", 350, cfg["drive"]["turn_speed"], (0, 0, 0)) == (True, 350, "")
    # seen again by the camera: snaps back and the uncertainty resets
    p2w = _p2w_identity()
    ko2 = VialKeepOut(cfg)
    ko2.vials.append({"x": 3.0, "y": 52 + 1.4 + 6.2 + 9.0, "hits": 5, "seen_t": 1e18, "miss": 0, "ua": 20.0, "ur": 3.0})
    ko2.observe({"bottles": [{"box": [310, 400, 330, 480]}]}, (0.0, 0.0, 0.0), p2w)
    v = ko2.vials[0]
    assert len(ko2.vials) == 1 and v["ua"] == 0.0 and v["ur"] == ko2.c["sight_unc_cm"] and abs(v["x"]) < 0.1


def test_uncertain_vial_is_not_forgotten_just_because_it_is_not_where_expected(cfg):
    p2w = _p2w_identity()
    ko = VialKeepOut(cfg)
    ko.vials.append({"x": 0.0, "y": 70.0, "hits": 5, "seen_t": 1e18, "miss": 0, "ua": 30.0, "ur": 5.0})
    for _ in range(40):
        ko.observe({"bottles": []}, (0.0, 0.0, 0.0), p2w)
    assert len(ko.vials) == 1


def test_long_scan_does_not_box_the_robot_in(cfg):
    # Webots transport, 2026-12-20: after ~750 deg of slot-search turning (measured heading error <= 22 deg,
    # position error < 7 cm) the old 25 %-per-degree model (position part up to 40 cm) refused every turn even
    # with the remembered vials well clear. The mission now also backs away from the rows after a pick.
    for model in ("old", "new"):
        ko = ko_with(cfg, (-30.0, -26.0))                  # 40 cm from the robot centre, behind and to the left
        if model == "old":
            ko.c.update(unc_turn_frac=0.25, unc_turn_min_deg=0.0, unc_turn_shift_max_cm=40.0)
        for _ in range(24):                                # two full scans without seeing it again
            ko.moved((0, 0, 0), "right", 30.0)
        ok = ko.check("right", 300, cfg["drive"]["turn_speed"], (0, 0, 0))[0]
        assert ok is (model == "new"), model
    v = ko.vials[0]
    assert v["ua"] == pytest.approx(10.0 + 0.1 * 690.0) and v["ur"] == pytest.approx(1.5 + 8.0)
    assert v["ua"] > 3 * 22.0                              # still 3x the worst measured heading error
    # a vial 30 cm away after the same scans still blocks the turn (clearance + drift + 8 cm wobble)
    near = ko_with(cfg, (-24.0, -18.0))
    for _ in range(24):
        near.moved((0, 0, 0), "right", 30.0)
    assert not near.check("right", 300, cfg["drive"]["turn_speed"], (0, 0, 0))[0]
    # straight moves still add the full bearing error on top
    ko.moved((0, 0, 0), "forward", 20.0)
    assert ko.vials[0]["ur"] > 9.5 + 20.0 * 0.05


def test_set_down_spot_check_turns_uncertain_vials_round_the_robot(cfg):
    ko = VialKeepOut(cfg)
    spot = (0.0, 13.4)                                      # arm frame: 19.6 cm ahead of the chassis centre
    # 80 cm away with 40 deg of heading error: still 80 cm from the robot, never near a spot 20 cm ahead
    ko.vials = [{"x": 50.0, "y": 62.0, "hits": 5, "seen_t": 1e18, "miss": 0, "ua": 40.0, "ur": 9.5}]
    assert not ko.occupied((0, 0, 0), spot, 9.8)
    # 25 cm away, 30 deg off the spot's bearing: the heading error can swing it onto the spot
    ko.vials = [{"x": 12.5, "y": 21.6, "hits": 5, "seen_t": 1e18, "miss": 0, "ua": 30.0, "ur": 1.5}]
    assert ko.occupied((0, 0, 0), spot, 9.8)
    ko.vials[0]["ua"] = 0.0                                 # seen just now: 12.6 cm from the spot, clear of 9.8 + 1.5
    assert not ko.occupied((0, 0, 0), spot, 9.8)


def test_long_arm_moves_straight_up_across_and_down(cfg):
    """D38: pick and place move the fingertips up to the travel height, across, then straight down onto the
    target, with the gripper vertical all the way; a held vial is never swung low across the workspace."""
    _needs(cfg, "wrist")
    from main.app import Robot
    robot = Robot(load_config(), simulate=True, sim_bottles=0)
    try:
        ctrl = robot.ctrl
        ik, travel = ctrl.ik, ctrl._travel_z()
        ctrl.arm.step_delay = 0
        ctrl.time_scale = 1000.0
        seen = []
        orig = ctrl.arm.move_to

        def rec(target, *a, **kw):
            ok = orig(target, *a, **kw)
            seen.append(dict(ctrl.arm.angles))
            return ok
        ctrl.arm.move_to = rec
        ctrl.holding = 7
        target = (0.0, 81.0)
        r = ctrl.do_place(platform=7, target_xy=target)
        assert r["ok"], r
        lowest_far = min(ik.forward(a)[2] for a in seen
                         if math.hypot(ik.forward(a)[0] - target[0], ik.forward(a)[1] - target[1]) > 0.5)
        assert lowest_far >= min(travel, ik.forward(seen[0])[2]) - 0.3, lowest_far
        for a in seen:
            q1, q2, w = (ik._geo(j, a[j]) for j in ("shoulder", "elbow", "wrist"))
            if ik.forward(a)[2] < travel - 0.3:               # everything below the travel height is vertical
                assert abs((q1 - q2) + w) < 1.0
    finally:
        robot.shutdown()


def test_telescoping_forearm_reaches_the_whole_plate_upright(cfg):
    """D39: the forearm telescopes 31-45 cm; every reach uses a length inside that range, keeps the gripper
    vertical, and lands the fingertips on the target."""
    _needs(cfg, "extend")
    ik = ArmIK(cfg)
    assert ik.has_slide and (ik.l_min, ik.l_max) == (31.0, 45.0)
    z_place = float(ik.k["grasp_z_cm"]) + float(ik.k["place_z_cm"]) + 0.5
    for y, z in [(13.4, 3.2), (23.8, 25.0), (20.0, z_place), (40.0, z_place), (60.0, z_place), (81.0, z_place),
                 (81.0, 25.0), (85.0, z_place)]:
        a = ik.inverse(0.0, y, z)
        assert ik.l_min - 1e-6 <= ik.forearm_of(a) <= ik.l_max + 1e-6
        q1, q2, w = (ik._geo(j, a[j]) for j in ("shoulder", "elbow", "wrist"))
        assert (q1 - q2) + w == pytest.approx(0.0, abs=0.15)
        assert ik.forward(a) == pytest.approx((0.0, y, z), abs=0.1)
    with pytest.raises(Unreachable):
        ik.inverse(0.0, 95.0, z_place)                       # beyond 40 + 45 cm


def test_telescoping_forearm_picks_the_shortest_length_and_holds_it_along_a_path(cfg):
    _needs(cfg, "extend")
    ik = ArmIK(cfg)
    assert ik.forearm_of(ik.inverse(0.0, 40.0, 9.2)) == pytest.approx(31.0)       # fully retracted is enough
    assert ik.forearm_of(ik.inverse(0.0, 81.0, 9.2)) > 31.0                       # the deepest spot needs more
    travel = float(ik.k["travel_z_cm"])
    for target, hover, z in (((0.0, 81.0), 15.2, 9.2), ((-0.7, 13.2), 9.2, 3.2), ((0.0, 40.0), 15.2, 9.2)):
        start = ik.inverse(0.0, 23.8, 25.0)
        path = [start] + ik.line_path(start, ik.via_travel(start, *target, hover, z), 100)
        for a, b in zip(path, path[1:]):
            dl = abs(ik.forearm_of(b) - ik.forearm_of(a))
            assert dl <= 0.51                                                    # small slide steps only
            if dl > 1e-6:                                                        # ... with the fingertips still,
                assert ik.forward(b) == pytest.approx(ik.forward(a), abs=0.1)
                assert ik.forward(b)[2] >= travel - 0.1                          # ... and only at travel height


def test_linear_servo_is_driven_1_to_2_ms_and_never_rushed(cfg):
    """The L16-R linear servo: 1.0 ms = retracted, 2.0 ms = extended; the arm driver stretches any move so the
    slide is never commanded faster than arm.max_deg_per_s."""
    _needs(cfg, "extend")
    from main.hardware.arm import ArmController
    from main.hardware.pca9685 import angle_to_count
    lo, hi = cfg["arm"]["limits"]["extend"]
    assert angle_to_count(lo) == round(1000 * 4096 * 50 / 1e6)          # 1.0 ms at 50 Hz
    assert angle_to_count(hi) == round(2000 * 4096 * 50 / 1e6)          # 2.0 ms

    class Pca:
        simulated = True

        def __init__(self):
            self.writes = []

        def set_angle(self, ch, a):
            self.writes.append((ch, a))

    import time as _t
    arm = ArmController(cfg, Pca())
    arm.step_delay, sleeps = 0.015, []
    real = _t.sleep
    _t.sleep = lambda s: sleeps.append(s)
    try:
        arm.angles["extend"] = lo
        assert arm.move_to({"extend": hi})
    finally:
        _t.sleep = real
    rate = cfg["arm"]["max_deg_per_s"]["extend"]
    assert sum(sleeps) >= (hi - lo) / rate - 0.05


def test_telescoping_upper_arm_adapts_and_keeps_the_gripper_upright(cfg):
    """D40: the upper arm telescopes 30-40 cm. Every reach keeps the gripper vertical and lands on the target; near
    the robot both stages retract (less elbow fold), the deepest spot still works, and a length change on a path
    only happens with the fingertips still, at the travel height."""
    _needs(cfg, "upper_extend")
    ik = ArmIK(cfg)
    assert ik.has_lift and (ik.u_min, ik.u_max) == (30.0, 40.0)
    z_place = float(ik.k["grasp_z_cm"]) + float(ik.k["place_z_cm"]) + 0.5
    for y, z in [(13.4, 3.2), (23.8, 25.0), (20.0, z_place), (60.0, z_place), (81.0, z_place), (81.0, 25.0)]:
        a = ik.inverse(0.0, y, z)
        assert ik.u_min - 1e-6 <= ik.upper_of(a) <= ik.u_max + 1e-6
        q1, q2, w = (ik._geo(j, a[j]) for j in ("shoulder", "elbow", "wrist"))
        assert (q1 - q2) + w == pytest.approx(0.0, abs=0.15)
        assert ik.forward(a) == pytest.approx((0.0, y, z), abs=0.1)
    near = ik.inverse(0.0, 13.4, 3.2)
    full = ik.inverse(0.0, 13.4, 3.2, upper_cm=ik.u_max)                         # D39 arm: 163.6 deg
    assert ik.upper_of(near) < ik.u_max                                          # retracted near the robot ...
    assert abs(ik._geo("elbow", near["elbow"])) < abs(ik._geo("elbow", full["elbow"]))   # ... so it folds less
    travel = float(ik.k["travel_z_cm"])
    start = ik.inverse(0.0, 23.8, 25.0)
    path = [start] + ik.line_path(start, ik.via_travel(start, 0.0, 81.0, 15.2, z_place), 100)
    for a, b in zip(path, path[1:]):
        du = abs(ik.upper_of(b) - ik.upper_of(a))
        if du > 1e-6:
            assert du <= 0.51
            assert ik.forward(b) == pytest.approx(ik.forward(a), abs=0.1)
            assert ik.forward(b)[2] >= travel - 0.1
    lo, hi = cfg["arm"]["limits"]["upper_extend"]
    assert ik._servo("upper_extend", 30.0) == pytest.approx(lo) and ik._servo("upper_extend", 40.0) == pytest.approx(hi)



def test_forget_vials_out_of_sight_frees_a_boxed_in_robot_but_keeps_vials_in_view(cfg):
    """2026-12-21 manual session: a vial 27 cm left, 35 cm behind (never re-sighted: the camera faces forward) had
    grown ~25 cm of uncertainty, so reversing and turning were refused, and at the table edge nothing else was
    allowed. The person driving can drop vials out of sight; a vial in view still blocks."""
    import time
    from main.core.safety import SafetyGuard
    ko = VialKeepOut(cfg)
    stale = {"x": -27.0, "y": -35.0, "hits": 9, "seen_t": time.time() - 120, "miss": 0, "ua": 40.0, "ur": 25.5}
    ahead = {"x": 0.0, "y": 10.7 + 1.4 + 1.0, "hits": 9, "seen_t": time.time(), "miss": 0, "ua": 0.0, "ur": 1.5}
    ko.vials = [stale, ahead]
    pose, sp, tsp = (0.0, 0.0, 0.0), cfg["drive"]["speed"], cfg["drive"]["turn_speed"]
    assert not ko.check("back", 250, sp, pose)[0]
    assert not ko.check("left", 250, tsp, pose)[0]
    dropped = ko.forget_unseen()
    assert dropped == [(-27.0, -35.0)] and ko.vials == [ahead]
    assert ko.check("back", 250, sp, pose)[0]
    assert not ko.check("forward", 250, sp, pose)[0]            # the vial in view still blocks

    g = SafetyGuard(cfg, simulated=True)
    assert g.validate({"type": "forget_vials"}, "web", {"mode": "manual"}).ok
    assert not g.validate({"type": "forget_vials"}, "web", {"mode": "auto"}).ok
    for src in ("ai", "auto", "voice"):
        assert not g.validate({"type": "forget_vials"}, src, {"mode": "manual"}).ok


def test_a_vial_map_that_fails_does_not_count_as_fresh():
    """A map update that crashed on every frame counted as fresh: AUTO drove with an empty map into two vials."""
    import time
    from main.autonomy.keepout import VialKeepOut
    from main.core.settings import load_config
    from main.hardware import webots as wb
    cfg = wb.apply_config(load_config())
    p2w, ko, t0 = wb.front_camera_p2w(cfg), VialKeepOut(cfg), time.time() - 0.01
    good, ko.locate = ko.locate, None                    # every frame with something in it fails
    obs = {"bottles": [{"box": [300, 200, 330, 270]}]}
    for _ in range(3):
        with pytest.raises(TypeError):
            ko.observe(obs, (0.0, 0.0, 0.0), p2w)
    assert ko.last_obs_t > 0 and ko.frames_since(t0) == 0     # the camera feeds it, but nothing was mapped: no driving
    ko.locate = good
    ko.observe(obs, (0.0, 0.0, 0.0), p2w)
    assert ko.frames_since(t0) == 1
