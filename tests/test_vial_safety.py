"""Vial safety guards: the drive keep-out (keepout.py) and the wrist-camera grasp check (grasp_check.py)."""
import math

import cv2
import numpy as np
import pytest

from main.autonomy.grasp_check import GraspCheck, find_cap, grasp_check_config
from main.autonomy.keepout import VialKeepOut
from main.core.settings import load_config
from main.hardware.ik import ArmIK, PixelToWorld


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
    return d["forward_cm_per_s"] * ms / 1000.0 if direction in ("forward", "back") else d["turn_deg_per_s"] * ms / 1000.0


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


def test_vertical_reach_is_where_the_forearm_hangs_straight_down(cfg):
    ik = ArmIK(cfg)
    z = float(ik.k["grasp_z_cm"])
    r = ik.vertical_reach(z)
    a = ik.inverse(0.0, r, z)
    q1, q2 = ik._geo("shoulder", a["shoulder"]), ik._geo("elbow", a["elbow"])
    assert q1 - q2 == pytest.approx(-90.0, abs=0.3)
