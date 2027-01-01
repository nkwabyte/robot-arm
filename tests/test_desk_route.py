"""Way round the vials, front-row destinations and position fixes (D46)."""
import math
import threading
import time
from types import SimpleNamespace

import pytest

from main.autonomy.desk_route import DeskRoute
from main.autonomy.keepout import VialKeepOut
from main.core.settings import load_config

GRID = [(x, y - 45.0) for y in (120, 145, 170) for x in (-37.5, -12.5, 12.5, 37.5)]     # odometry of the Webots world


@pytest.fixture
def desk():
    return DeskRoute(load_config())


def _swept(desk, pose, legs, end):
    """Smallest distance from the route's lines to any vial."""
    p, best = pose[:2], 1e9
    for kind, g in legs + [("go", end)]:
        if kind == "face":
            continue
        q = (p[0], g) if kind == "back" else g
        for v in GRID:
            for i in range(101):
                t = i / 100
                best = min(best, math.hypot(p[0] + t * (q[0] - p[0]) - v[0], p[1] + t * (q[1] - p[1]) - v[1]))
        p = q
    return best


def test_only_spots_beside_the_grid_can_be_reached(desk):
    assert sorted(desk.free(GRID, 0)) == [700, 701, 713, 714]
    assert desk.why_not(707, GRID) == "vials stand in the way"
    assert desk.why_not(707, []) is None


def test_unreachable_choice_moves_to_nearest_reachable_spot(desk):
    node, asked, why = desk.resolve(0.0, GRID)
    assert asked == 707 and node in (701, 713) and why
    assert desk.resolve(70.0, GRID)[0] == 700


@pytest.mark.parametrize("node", [700, 701, 713, 714])
@pytest.mark.parametrize("start", [(-10.0, 57.0, 349.0), (10.0, 57.0, 11.0), (60.0, 130.0, 0.0)])
def test_route_keeps_clear_of_every_vial(desk, node, start):
    grid = [v for v in GRID if math.hypot(v[0] - start[0], v[1] - start[1]) > 20.0]
    lane = desk.lane_x(node, GRID)[0]
    legs = desk.route(start, lane, grid)
    # the robot's own start is beside vials it already kept clear of: look at the way from the first turn on
    p = (start[0], legs[0][1], 0.0) if legs and legs[0][0] == "back" else start
    assert _swept(desk, p, [l for l in legs if l[0] != "back"], (lane, desk.row_y - 25.0)) >= desk.lane - 0.1


def test_open_desk_goes_straight(desk):
    assert desk.route((62.0, 60.0, 0.0), 60.0, []) == []


def test_side_lane_not_past_a_filled_neighbour(desk):
    assert desk.lane_x(701, GRID)[0] == pytest.approx(63.0, abs=0.1)           # a little outside for more room...
    desk.filled.add(700)
    assert desk.lane_x(701, GRID)[0] == pytest.approx(62.0, abs=0.1)           # ...but not next to a vial on spot 700
    desk.c["lane_margin_cm"] = 10.0                          # needs a lane further out, past the filled spot
    assert "beside" in desk.why_not(701, GRID)
    assert desk.free(GRID, 0) == [714, 713]


def test_auto_prefers_the_lanes_with_most_room(desk):
    assert desk.free(GRID, -10.0)[:2] == [714, 700]


def test_rods_and_floor_are_not_vials_but_real_vials_are(desk):
    assert desk.is_rod(-78.0, 149.8, 0.45)
    assert not desk.is_rod(-78.0, 149.8, 1.0)                # a vial standing in front of the rod
    assert not desk.is_rod(37.5, 125.0, 0.45)
    assert desk.off_desk(-104.0, 5.0) and not desk.off_desk(85.0, 5.0)


ROW = [(x * 10.0, 166.5) for x in range(-7, 8)]


def _dots(ko, true, xs):
    return [ko._to_chassis(true, x, 166.5) for x in xs]


def test_pose_fix_from_plate_dots():
    ko = VialKeepOut(load_config())
    ko.vials = [{"x": 37.5, "y": 100.0, "hits": 9, "seen_t": 0, "miss": 0, "ua": 25.0, "ur": 25.0, "pe": 1.0}]
    ko.moved((0, 0, 0), "forward", 40.0)
    ko.dx_cm = 8.0                                           # could be a dot off, but the end of the row is in view
    true, odo = (62.0, 128.0, 2.0), (67.0, 125.0, 0.0)
    dots = _dots(ko, true, (50.0, 60.0, 70.0))
    assert ko.relocalize_plate(dots, odo, ROW) is None       # one frame is not enough
    x, y, h = ko.relocalize_plate(dots, odo, ROW)
    assert abs(x - 62.0) < 0.1 and abs(y - 128.0) < 0.1 and abs(h - 2.0) < 0.1
    assert ko.vials[0]["ua"] <= 3.0 and ko.vials[0]["ur"] <= 5.6


def test_no_fix_when_the_dots_could_be_any():
    ko = VialKeepOut(load_config())
    ko.moved((0, 0, 0), "forward", 40.0)
    ko.dx_cm = 8.0
    dots = _dots(ko, (0.0, 128.0, 0.0), (-10.0, 0.0, 10.0))  # the middle of the row: no end in view
    assert [ko.relocalize_plate(dots, (4.0, 128.0, 0.0), ROW) for _ in range(3)] == [None] * 3


def test_one_vial_entered_twice_is_merged_but_two_vials_side_by_side_are_not():
    import numpy as np

    class P2W:
        H = np.eye(3)

        def map(self, u, v):
            return u, v
    ko = VialKeepOut(load_config())
    v = lambda x, ur: {"x": x, "y": -50.0, "hits": 5, "seen_t": 1e12, "miss": 0, "ua": 0.0, "ur": ur}
    ko.vials = [v(0.0, 38.0), v(0.5, 2.0), v(3.4, 2.0)]
    ko.observe({"bottles": []}, (0.0, 0.0, 0.0), P2W())
    assert sorted((w["x"], w["ur"]) for w in ko.vials) == [(0.5, 2.0), (3.4, 2.0)]


def test_vials_show_whether_the_robot_really_moved():
    import numpy as np

    class P2W:
        H = np.eye(3)

        def map(self, u, v):
            return u, v
    for moved, ok in ((True, True), (False, False)):
        ko = VialKeepOut(load_config())
        ko._standing_size = lambda *a, **k: True
        ko.frame_wh = (640, 480)
        ko.vials = [{"x": x, "y": 80.0, "hits": 9, "seen_t": 1e12, "miss": 0, "ua": 0.0, "ur": 1.5} for x in (-12.5, 12.5)]
        odo = true = 0.0
        for _ in range(4):                                   # four 3.5 cm pulses
            odo += 3.5
            true += 3.5 if moved else 0.0
            ko.moved((0.0, odo - 3.5, 0.0), "forward", 3.5)
            box = lambda x: (x, 0.0, x, 80.0 - 1.4 - true - 6.2)
            fix = ko.relocalize({"bottles": [{"box": box(-12.5)}, {"box": box(12.5)}]}, (0.0, odo, 0.0), P2W())
            odo = fix[1] if fix else odo
        assert (ko.moved_ok_t > 0) == ok


def test_far_sightings_do_not_move_a_vial_mapped_from_near():
    import numpy as np

    class P2W:
        H = np.eye(3)

        def map(self, u, v):
            return u, v
    ko = VialKeepOut(load_config())
    ko._standing_size = lambda *a, **k: True
    ko.vials = [{"x": 0.0, "y": 100.0, "hits": 9, "seen_t": 1e12, "miss": 0, "ua": 0.0, "ur": 1.5, "d": 30.0, "pe": 1.0}]
    for _ in range(20):                                      # seen 3 cm too far from 100 cm away
        ko.observe({"bottles": [{"box": (0.0, 0.0, 0.0, 103.0 - 1.4 - 6.2)}]}, (0.0, 0.0, 0.0), P2W())
    v, = ko.vials
    assert v["y"] == 100.0 and v["ur"] >= 2.9                # position kept, both places guarded
    ko.observe({"bottles": [{"box": (0.0, 0.0, 0.0, 106.0 - 1.4 - 6.2)}]}, (0.0, 0.0, 0.0), P2W())
    assert ko.vials[0]["y"] > 100.5                          # it really is somewhere else: follow it


def test_pose_from_vials_trusts_direction_more_than_distance():
    ko = VialKeepOut(load_config())
    ko.p_cm, ko.p_deg = 16.0, 9.0
    vials = [{"x": 37.5, "y": 100.0}, {"x": 37.5, "y": 125.0}, {"x": 12.5, "y": 125.0}]
    true = (66.0, 14.0, 357.0)
    pairs = []
    for i, v in enumerate(vials):                            # each seen 1.5-3.5 cm too far away
        x, y = ko._to_chassis(true, v["x"], v["y"])
        d = math.hypot(x, y - 9.9)
        k = (d + (1.5, 3.5, 2.5)[i]) / d
        pairs.append((v, (x * k, 9.9 + (y - 9.9) * k)))
    (x, y, h), var, var_deg, used = ko._estimate_pose((63.0, 11.0, 0.0), pairs)
    # better than before, but sideways and heading errors look nearly alike from vials on one side only
    assert abs(h - 357.0) < 2.2 and abs(x - 66.0) < 3.0 and abs(y - 14.0) < 3.5 and len(used) == 3
    assert var < 16.0 and var_deg < 9.0
    # the plate's edge (1 deg, 2 cm off) as well: the heading is held by a line that does not depend on the map
    (x, y, h), _, _, _ = ko._estimate_pose((63.0, 11.0, 0.0), pairs, (356.5, 13.0, 0.5, 1.0))
    assert abs(h - 357.0) < 1.0 and abs(x - 66.0) < 1.8
    # an "edge" far from where the plate is, is something else
    (_, _, h2), _, _, _ = ko._estimate_pose((63.0, 11.0, 0.0), pairs, (340.0, 40.0, 0.5, 1.0))
    assert abs(h2 - 357.0) < 2.2


def test_pose_from_the_plate_edge():
    d = DeskRoute(load_config())
    for h in (-8.0, 0.0, 5.0):                               # chassis centre 80 cm in front of the edge
        r = math.radians(-h)
        e = {"n": (math.sin(r), math.cos(r)), "dist": 80.0 - 6.2 * math.cos(r)}
        got, y, _, _ = d.pose_from_edge(e, 6.2)
        assert abs((got - h + 180) % 360 - 180) < 1e-6 and abs(y - (166.5 - 10.8 - 80.0)) < 1e-6
    assert d.pose_from_edge(None, 6.2) is None


def test_reversing_steers_away_from_the_vials():
    d = DeskRoute(load_config())
    grid = [(x, y) for x in (-37.5, -12.5, 12.5, 37.5) for y in (75.0, 100.0, 125.0)]
    assert d.back_x(-59.0, grid) < -62.0 and d.back_x(59.0, grid) > 62.0
    assert d.back_x(-69.0, grid) == -69.0                    # room enough: straight back
    assert abs(d.back_x(-64.0, grid)) <= 90.0 - 10.7 - 9.0


def test_refined_plate_edge_reads_a_small_tilt():
    """~1 m away the edge covers 2-3 pixel rows: a tilt of a few degrees must still be measured, also past the plate's
    end, where a dark wall goes on in the same picture."""
    import copy
    import cv2
    import numpy as np
    from main.hardware import webots as wb
    from main.vision.plate_row import PlateRow, plate_edge, refine_edge
    cfg = wb.apply_config(copy.deepcopy(load_config()))
    row = PlateRow(cfg, wb.front_camera_p2w(cfg))
    z = float(row.c["plate_z_cm"]) - float(row.c["plate_thick_cm"])
    hc, cy = float(row.c["cam_height_cm"]), float(row.c["cam_ahead_cm"])
    Hinv, k = np.linalg.inv(row.p2w.H), (hc - z) / hc

    def px(x, y):
        q = Hinv @ np.array([x / k, cy + (y - cy) / k, 1.0])
        return q[0] / q[2], q[1] / q[2]
    for tilt in (-4.0, 0.0, 3.0):
        m = math.tan(math.radians(tilt))
        a, b = px(-60, 90 - 60 * m), px(20, 90 + 20 * m)
        big = np.full((480 * 4, 640 * 4, 3), 150, np.uint8)
        poly = [(a[0], a[1] - 30), (b[0], b[1] - 30), b, a]
        cv2.fillPoly(big, [np.array([(u * 4, v * 4) for u, v in poly], np.int32)], (40, 40, 40))
        cv2.rectangle(big, (int(b[0] * 4) + 240, 0), (2559, int(b[1] * 4) + 25), (45, 45, 45), -1)
        frame = cv2.resize(big, (640, 480), interpolation=cv2.INTER_AREA)
        e = refine_edge(row, frame, plate_edge(row, frame))
        assert e is not None
        assert abs(math.degrees(math.atan2(e["n"][0], e["n"][1])) + tilt) < 0.7 and abs(e["n"][1] * 90 - e["dist"]) < 2.0


def test_next_vial_is_one_with_a_free_way_from_the_front():
    d = DeskRoute(load_config())
    grid = [(x, y) for y in (75.0, 100.0, 125.0) for x in (-37.5, -12.5, 12.5, 37.5)]
    assert d.next_vial(grid, 5.0) == (12.5, 75.0)
    assert d.next_vial(grid, 5.0, tried=[(12.0, 76.0)]) == (-12.5, 75.0)
    left = [v for v in grid if v not in ((12.5, 75.0), (-12.5, 75.0))]
    assert d.next_vial(left, 30.0) == (37.5, 75.0)           # front row first, never one behind another
    assert d.next_vial([(0.0, 75.0), (10.0, 75.0)], 0.0) is None    # two so close that the robot touches the other
    assert d.next_vial([], 0.0) is None
    assert d.route_home((-69.0, 130.0, 0.0), grid, -37.5)[1] == ("go", (-37.5, 10.0))


def _auto_mission(vials, pose=(0.0, 0.0, 0.0), holding=None):
    """A Mission with only what the automatic desk mission uses (no threads, no hardware)."""
    from types import SimpleNamespace as NS
    from main.autonomy.mission import Mission
    from main.vision.label_book import LabelBook
    m = Mission.__new__(Mission)
    log = []
    m.cfg = dict(load_config()["mission"])
    m.desk = DeskRoute(load_config())
    m.nav = NS(pose=lambda: pose)
    m.ctrl = NS(holding=holding, say=lambda s, *a: log.append(s), emit=lambda *a: None, stop=lambda: None,
                keepout=NS(confirmed=lambda hits=0: list(vials), reach_blocker=lambda *a: None))
    m.targeting = NS(pick=None, place=None, clear=lambda *a: None)
    m.targeting.select_vial_near = lambda v, obs: setattr(m.targeting, "pick", {"world": v, "number": None}) or True
    m.registry, m.mem = None, NS(end_run=lambda *a: None)
    m.labels, m.can_read_labels = LabelBook(), True
    m.start_pose = None
    m._reset_progress()
    m._set = lambda st, d="": (setattr(m, "state", st), setattr(m, "detail", d))
    m._finish = lambda why, ok=True: m._set("COMPLETE" if ok else "FAILED", why)
    m.pause = lambda why="": m._set("PAUSED", why)
    m.auto_run, m.click_mode, m.state = True, False, "SEARCH"
    return m, log


GRID = [(x, y) for y in (75.0, 100.0, 125.0) for x in (-37.5, -12.5, 12.5, 37.5)]


def test_auto_goes_for_one_vial_and_finishes():
    m, _ = _auto_mission(GRID)
    m._auto_search({})
    assert m.state == "TRACK" and m.click_mode and m.targeting.pick["world"][1] == 75.0
    m._click_end("object placed")
    assert m.state == "COMPLETE" and "front row" in m.detail and not m.click_mode


def test_auto_stands_in_front_of_the_next_vial_instead_of_turning_round():
    left = [v for v in GRID if v not in ((12.5, 75.0), (-12.5, 75.0))]
    m, _ = _auto_mission(left)
    m._search_turn = lambda *a, **k: pytest.fail("no looking round while vials are on the map")
    m._auto_search({})
    assert m.state == "SEARCH" and m.route[0][0] == "go" and abs(m.route[0][1][0]) == 37.5


def test_auto_failures_try_another_vial_or_keep_the_held_one():
    m, _ = _auto_mission(GRID)
    m._auto_search({})
    first = m.vials_tried[0]
    m._click_end("pick failed", ok=False)
    assert m.state == "SEARCH" and not m.click_mode
    m._auto_search({})
    assert m.vials_tried[1] != first
    m.ctrl.holding = 2
    m._click_end("the way is blocked", ok=False)
    assert m.state == "PAUSED" and m.ctrl.holding == 2


def test_auto_ends_when_no_vial_can_be_reached():
    m, _ = _auto_mission([(0.0, 75.0), (10.0, 75.0)])
    m._search_turn = lambda *a, **k: pytest.fail("no turning in circles")
    for _ in range(15):
        if m.state == "SEARCH":
            m._auto_search({})
    assert m.state == "FAILED"


def test_auto_does_not_pick_when_no_spot_is_left():
    m, _ = _auto_mission(GRID)
    m.desk.filled = {700, 701, 713, 714}
    m._auto_search({})
    assert m.state == "FAILED" and "spot" in m.detail and m.targeting.pick is None


def test_box_correction_moves_a_vial_nearer_but_never_hides_it():
    """The detector's box ends above the base: 'box_bottom_frac' corrects the place, not whether it is a vial."""
    from main.hardware import webots as wb
    cfg = wb.apply_config(load_config())
    p2w = wb.front_camera_p2w(cfg)
    ko = VialKeepOut(cfg)
    frac, seen = ko.c["box_bottom_frac"], 0
    assert frac > 0
    for bottom in range(200, 470, 10):
        for h in range(20, 300, 10):
            box = [300, bottom - h, 340, bottom]
            ko.c["box_bottom_frac"] = 0.0
            raw = ko.locate(box, (0.0, 0.0, 0.0), p2w)
            ko.c["box_bottom_frac"] = frac
            new = ko.locate(box, (0.0, 0.0, 0.0), p2w)
            assert (raw is None) == (new is None)
            if raw is not None:
                seen += 1
                assert new[1] <= raw[1]
    assert seen > 20


def test_a_delivered_vial_does_not_grow_until_it_blocks_the_plate():
    """Its uncertainty is bounded by every pose fix like that of a seen vial - and it is still on the map."""
    ko = VialKeepOut(load_config())
    ko.p_cm = ko.p_deg = 1.0
    ko.placed((61.0, 143.0, 0.0), (9.0, 13.0))
    v = ko.vials[0]
    v["ua"], v["ur"] = 60.0, 40.0                        # after a long drive
    row = [(x, 166.5) for x in range(-70, 71, 10)]
    pose = (60.0, 125.0, 0.0)
    dots = [(x - 60.0, 41.5) for x in (40, 50, 60, 70)]
    for _ in range(2):                                   # two pictures that agree
        ko.moved_t = 1.0
        fix = ko.relocalize_plate(dots, pose, row)
    assert fix is not None
    assert v in ko.vials and 1.5 <= v["ur"] < 8.0 and v["ua"] <= 2.0


def test_the_picked_vial_and_the_map_agree_on_its_place():
    from main.hardware import webots as wb
    from main.vision.targeting import ClickTargeting
    cfg = wb.apply_config(load_config())
    p2w, ko = wb.front_camera_p2w(cfg), VialKeepOut(cfg)
    t = ClickTargeting.__new__(ClickTargeting)
    t.p2w, t.base_ahead, t.radius = p2w, ko.c["base_axis_ahead_cm"], ko.r
    t.box_low, t.frame_h = ko.c["box_bottom_frac"], 480
    t.nav = type("N", (), {"pose": staticmethod(lambda: (5.0, 10.0, 12.0))})()
    seen = 0
    for box in ([300, 200, 330, 270], [200, 220, 240, 330], [400, 180, 420, 225]):
        a, b = ko.locate(box, (5.0, 10.0, 12.0), p2w), t._box_world(box)
        if a is not None:
            seen += 1
            assert math.hypot(a[0] - b[0], a[1] - b[1]) < 0.1
    assert seen


def test_reversing_steers_back_from_the_desk_side():
    d = DeskRoute(load_config())
    room = float(d.c["half_width_cm"]) - d.half_w - float(d.c["edge_margin_cm"])
    for px in (-76.0, -72.0, 72.0, 78.0):
        x = d.back_x(px, GRID)
        assert abs(x + float(d.c["start_x_cm"])) <= room + 1e-6 and abs(x - px) < 9.0
    assert d.back_x(-68.0, GRID) == -68.0                # inside with room to the vials: straight back


def test_a_sighting_at_a_rod_is_kept_but_not_moved_toward_the_robot():
    from main.hardware import webots as wb
    cfg = wb.apply_config(load_config())
    p2w, ko, d = wb.front_camera_p2w(cfg), VialKeepOut(cfg), DeskRoute(cfg)
    ko.is_rod, ko.off_desk = d.is_rod, d.off_desk
    ry = d.row_y - d.row_in + float(d.c["rod_behind_edge_cm"])
    rod_x = max(d.c["rod_x_cm"]) - float(d.c["start_x_cm"])
    box = [300, 160, 340, 235]                           # as wide as a vial
    x, y = ko.locate(box, (0.0, 0.0, 0.0), p2w, raw=True)
    pose = (rod_x - x, ry - y, 0.0)
    for _ in range(3):
        ko.observe({"bottles": [{"box": box}]}, pose, p2w)
    assert len(ko.confirmed()) == 1 and abs(ko.confirmed()[0][1] - ry) < 0.5


def test_a_stop_in_the_lane_is_looked_at_again_from_the_front_twice():
    m, log = _auto_mission(GRID, pose=(70.0, 95.0, 0.0), holding=2)
    m.row_node, m.lane_x = 700, 70.0
    m._route_to_spot = lambda: None
    m._row_go = lambda *a, **k: (m.row_target, False, "something in front of the robot stops it short of the plate")
    m.turn_refused = False
    for tries in (1, 2):
        m.route, m.row_target = [], (70.0, 166.0)
        assert m._desk_transport({}, "the object") == (False, None)
        assert m.lane_tries == tries and m.route[0][0] == "back"
    m.route, m.row_target = [], (70.0, 166.0)
    assert m._desk_transport({}, "the object")[1]        # third time: it says so and the mission pauses


def test_past_the_desk_side_a_sighting_keeps_its_place_as_detected():
    from main.hardware import webots as wb
    cfg = wb.apply_config(load_config())
    p2w, ko, d = wb.front_camera_p2w(cfg), VialKeepOut(cfg), DeskRoute(cfg)
    ko.is_rod, ko.off_desk = d.is_rod, d.off_desk
    box = [585, 190, 625, 274]                           # shaped like a vial (tiles: see the next test)
    x, y = ko.locate(box, (0.0, 0.0, 0.0), p2w, raw=True)
    side = float(d.c["half_width_cm"]) - float(d.c["start_x_cm"])
    for beyond, blocks in ((2.0, True), (6.0, False)):   # within the tolerance it still blocks
        ko.clear()
        for _ in range(3):
            ko.observe({"bottles": [{"box": box}]}, (side + beyond - x, 40.0, 0.0), p2w)
        assert bool(ko.confirmed()) is blocks
        if blocks:
            assert abs(ko.confirmed()[0][0] - side - beyond) < 0.1


def _edge_map():
    from main.hardware import webots as wb
    cfg = wb.apply_config(load_config())
    p2w, ko, d = wb.front_camera_p2w(cfg), VialKeepOut(cfg), DeskRoute(cfg)
    ko.is_rod, ko.off_desk = d.is_rod, d.off_desk

    def seen(box, x, y=None):
        """The map after three frames with `box`, standing so that it is located at x (and y)."""
        bx, by = ko.locate(box, (0.0, 0.0, 0.0), p2w, raw=True)
        ko.clear()
        for _ in range(3):
            ko.observe({"bottles": [{"box": box}]}, (x - bx, 40.0 if y is None else y - by, 0.0), p2w)
        return ko.confirmed()
    return d, ko, seen


def test_a_vial_is_not_shut_in_by_itself_or_by_the_row_behind():
    d = DeskRoute(load_config())
    assert d.next_vial([(11.7, 48.9), (13.0, 51.9)], 15.0) is not None                # trial 47: one vial, on the map twice
    assert d.next_vial([(13.2, 54.4), (5.7, 65.7)], 5.0) == (13.2, 54.4)              # trial 135
    assert d.next_vial([(13.2, 54.4), (5.7, 61.0)], 5.0) == (5.7, 61.0) or d.next_vial(
        [(13.2, 54.4), (5.7, 61.0)], 5.0) is None                                      # really beside it: still in the way


def test_floor_tiles_at_the_desk_side_do_not_block_but_a_vial_there_does():
    """Trials 46, 91 and 121 stopped short of spot 700 for tiles mapped 0-4 cm inside the desk's edge."""
    d, _, seen = _edge_map()
    side = float(d.c["half_width_cm"]) - float(d.c["start_x_cm"])
    for tile in ([552, 180, 639, 237], [544, 210, 635, 269], [587, 244, 639, 289]):       # as detected in those trials
        assert not seen(tile, side - 2.0) and not seen(tile, side + 2.0)
        assert seen(tile, side - 20.0)                   # anywhere else on the desk even such a box is kept clear of
    for vial in ([585, 190, 625, 274], [560, 200, 595, 250]):                             # whole; half hidden
        assert seen(vial, side - 2.0)


def test_something_at_a_rod_is_judged_only_from_near_enough():
    """Trial 47: from 1.1 m the box round a rod took in the plate's edge, looked as wide as a vial, and stayed on the map."""
    d, ko, seen = _edge_map()
    rx, ry = max(d.c["rod_x_cm"]) - float(d.c["start_x_cm"]), d.row_y - d.row_in + float(d.c["rod_behind_edge_cm"])
    assert not seen([625, 81, 640, 107], rx, ry)         # as detected in trial 55, 1.2 m away
    assert seen([625, 81, 640, 107], rx - 30.0, ry)      # not at a rod: kept
    assert seen([300, 160, 340, 235], rx, ry)            # near, as wide as a vial: kept
    assert not seen([312, 160, 324, 235], rx, ry)        # near and thin: the rod


def test_a_label_is_read_from_every_stopping_place():
    """Trials 19 and 95 stopped 44.3-44.9 cm from vial 3: too near to read by one limit, not near enough to back off by
    the other. It used up its tries standing still and left the vial."""
    from main.autonomy import mission as mm
    m, *_ = _number_mission({GRID[2]: 3}, [3])
    v, near = GRID[2], mm.LOOK_CM[0]
    for gap in [near - 6.0 + 0.1 * i for i in range(180)]:
        pose = (v[0], v[1] - gap, 0.0)
        if m._in_front(pose, v, near - 2.0, near + 3.0):
            continue
        m._go_look(pose, [v], v, near)
        kind, goal = m.route[0]
        assert (pose[1] - goal > 2.0) if kind == "back" else (goal - pose[1] > 1.2 if kind == "step" else kind == "go"), gap


def test_going_back_to_a_half_read_label_allows_new_looks():
    from main.autonomy import mission as mm
    m, *_ = _number_mission({GRID[0]: 1, GRID[2]: 3}, [3])
    m.labels.add(GRID[2], [3] * 6, (12.5, 28.0))
    m._looks(GRID[2], add=len(mm.LOOK_CM))
    m._looks(GRID[2], "drive", 9)
    m._look_along([3], (0.0, 0.0, 0.0), [GRID[0], GRID[2]])
    assert m._looks(GRID[2]) == 0 and m._looks(GRID[2], "drive") == 0


def test_a_turn_refused_behind_the_vials_is_retried_from_the_side_lane():
    """Trials 37, 41, 54, 82 and 112: backing off 5 cm at a time only made the unseen vials less certain."""
    from tools.paper import corridor_route as cr
    d = cr.CorridorRoute(load_config())
    vials = [(cr.new_x(x, y + 45.0), cr.new_y(y + 45.0) - 45.0) for x, y in [(x, y - 45.0) for y in (120.0, 145.0, 170.0)
                                                                          for x in (-37.5, -12.5, 12.5, 37.5)]]
    for h, side in ((288.0, 64.0), (69.5, -64.0)):
        legs = d.retreat((side * 0.3, d.corridor_y, h), vials)
        assert legs[1] == ("rev", side) and legs[0][1] in (90.0, 270.0) and legs[-1] == ("face", 0.0)
        assert d.retreat((side, d.corridor_y, h), vials) == []                   # already there
    assert d.retreat((20.0, d.corridor_y, 3.0), vials) == []                     # not sideways
    assert d.retreat((20.0, -20.0, 90.0), vials) == []                           # in front of the vials
    assert DeskRoute(load_config()).retreat((20.0, d.corridor_y, 270.0), vials) == []
    m, _ = _auto_mission(GRID, pose=(20.0, d.corridor_y, 270.0), holding=2)
    m.after_return, m.route, m.route_fail = None, [("face", 0.0)], 0
    m.desk.retreat = lambda pose, vs: [("rev", 64.0)]
    paused = []
    m.pause = paused.append
    for want in (1, 2):
        m._route_blocked("turning to face the plate was refused")
        assert m.retreats == want and m.route == [("rev", 64.0)] and m.route_fail == 0
    m._pulse, m.drive_cfg = (lambda *a: None), {"forward_cm_per_s": 14.0}
    for _ in range(4):                                   # then as before: it stops for the operator
        m._route_blocked("turning to face the plate was refused")
    assert paused and m.retreats == 2


def test_reversing_keeps_away_from_things_on_both_sides():
    d = DeskRoute(load_config())
    assert d.back_x(70.0, GRID + [(88.0, 100.0)]) < 67.0


# ---------------------------------------------------------------------- start with bottle numbers (D47)
def _number_mission(numbers, targets):
    """The robot jumps to where each planned drive ends; labels are "read" only straight in front of a front vial."""
    from types import SimpleNamespace as NS
    vials = dict(numbers)
    at = {"pose": (0.0, 0.0, 0.0)}
    m, log = _auto_mission([], pose=None)
    m.nav = NS(pose=lambda: at["pose"])
    m.ctrl.keepout = NS(confirmed=lambda hits=0: list(vials), reach_blocker=lambda *a: None)
    m.targets = targets
    m.labels.clear()
    picked = []

    def run(steps=400, fail=()):
        for _ in range(steps):
            if m.state != "SEARCH":
                if m.state != "TRACK":
                    return
                n, w = m.target, m.targeting.pick["world"]
                picked.append((n, vials[w]))
                if n in fail:
                    m._click_end("pick failed", ok=False)
                    continue
                vials.pop(w)
                m.ctrl.holding = None
                m._click_end("object placed")
                continue
            if m.route:                              # the drive, done at once
                for kind, goal in m.route:
                    x, y, h = at["pose"]
                    at["pose"] = (goal[0], goal[1], h) if kind == "go" else (x, goal, h) if kind in ("back", "step") else (x, y, goal)
                m.route = []
                continue
            x, y, _ = at["pose"]
            for v, n in vials.items():
                if abs(v[0] - x) < 6 and 30 < v[1] - y < 52 and not any(
                        o[0] == v[0] and o[1] < v[1] for o in vials):
                    m.labels.add(v, [n] * 6 if n else [None] * 6, (x, y))
            m._auto_search({})
    return m, log, picked, run


NUMBERS = {v: i + 1 for i, v in enumerate(GRID)}


def test_numbered_start_fetches_exactly_the_wanted_bottles():
    m, _, picked, run = _number_mission(NUMBERS, [2, 4])
    run()
    assert m.state == "COMPLETE" and "2, 4" in m.detail
    assert sorted(picked) == [(2, 2), (4, 4)]            # (asked for, really standing there)


def test_numbered_start_never_picks_another_or_an_unread_bottle():
    m, _, picked, run = _number_mission(NUMBERS, [7])    # it stands behind bottle 3
    run()
    assert m.state == "FAILED" and not picked and "7" in m.detail and "behind" in m.detail
    m, log, picked, run = _number_mission({**NUMBERS, GRID[2]: None}, [3])      # its label cannot be read
    run()
    assert m.state == "FAILED" and not picked and any("Could not read" in t for t in log)


def test_numbered_start_gives_up_on_a_bottle_it_cannot_pick():
    m, _, picked, run = _number_mission(NUMBERS, [2, 3])
    run(fail=(2,))
    assert m.state == "FAILED" and picked.count((2, 2)) == 2 and (3, 3) in picked
    assert "could not pick bottle 2" in m.detail and "placed: 3" in m.detail


def test_numbered_start_refuses_while_another_bottle_is_held():
    m, _ = _auto_mission(GRID, holding=5)
    m._thread = None
    r = m.start([2])
    assert not r["ok"] and "bottle 5" in r["reason"]


def test_all_wanted_placed_on_the_last_spot_is_a_success():
    m, _, _, _ = _number_mission(NUMBERS, [2])
    m.done, m.desk.filled = {2}, {700, 701, 713, 714}
    m._auto_search({})
    assert m.state == "COMPLETE"


def test_label_votes_need_a_clear_majority_and_two_pictures():
    from main.vision.label_book import LabelBook, decide
    assert decide([3] * 5) == 3 and decide([3] * 4) is None and decide([3] * 5 + [8] * 3) is None
    assert decide([1] * 6 + [12] * 2) == 12              # "1" is what is left of "12" when a digit is cut off
    b, at = LabelBook(), (10.0, 75.0)
    for _ in range(5):
        b.add(at, [4] * 6, (10.0, 28.0))                 # the same view again and again
    assert b.number(at) is None and b.looked(at, (10.0, 28.5)) and not b.looked(at, (10.0, 31.5))
    b.add(at, [None] * 6, (10.0, 31.5))
    assert b.number(at) is None                          # nothing seen from the second distance
    b.add((11.0, 76.0), [None, 4, 4, None, 4, None], (10.0, 35.0))
    assert b.number(at) == 4 and b.number((35.0, 75.0)) is None


def test_labels_count_only_while_facing_the_bottle():
    from main.vision.label_book import facing
    assert facing((10.0, 28.0, 3.0), (12.0, 75.0)) and facing((10.0, 28.0, 357.0), (12.0, 75.0))
    assert not facing((10.0, 28.0, 13.0), (12.0, 75.0))      # turned: an 8 was read as 1
    assert not facing((10.0, 28.0, 0.0), (22.0, 75.0))


def test_numbered_start_does_not_loop_on_a_bottle_the_detector_never_shows():
    m, log, picked, run = _number_mission(NUMBERS, [4])
    m.targeting.select_vial_near = lambda v, obs: False
    run(3000)
    assert m.state == "FAILED" and not picked and any("cannot be selected" in t for t in log)


@pytest.mark.parametrize("text,said,ok", [("1", 1, True), ("4", 4, True), ("8", 8, True), ("12", 1, False), ("12", 12, True),
                                          ("10", 10, True), ("11", 1, False), ("3", 13, False)])
def test_a_single_digit_is_refused_when_the_print_is_two_digits_wide(text, said, ok):
    import cv2
    import numpy as np
    from main.vision.label_book import fits_print
    img = np.full((170, 80, 3), 170, np.uint8)
    img[:30] = 20                                        # the cap
    (w, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 3)
    cv2.putText(img, text, (40 - w // 2, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (20, 20, 20), 3)
    assert fits_print(img, said) is ok


def test_a_short_step_forward_is_really_driven():
    """"go" counts as arrived within 4 cm: the second look at a label came from the same spot and nothing was read."""
    m, _ = _auto_mission(GRID, pose=(37.5, 28.0, 0.0))
    sent = []
    m.ctrl.request = lambda cmd, src: sent.append(cmd) or {"ok": True}
    m._track_nav = lambda r: r
    m._go_look((37.5, 28.0, 0.0), GRID, GRID[3], 43.5)
    m._route_step("test")
    assert sent[0]["direction"] == "forward" and abs(sent[0]["distance_cm"] - 3.5) < 0.1


def test_a_ghost_straight_behind_a_bottle_does_not_hide_it():
    """Webots map of 2026-12-22: the next row's vial mapped 9 cm behind bottle 1, which was then passed over."""
    d = DeskRoute(load_config())
    front, ghost = (-37.7, 75.4), (-37.8, 84.8)
    vials = [front, ghost, (-37.5, 100.0), (-11.7, 74.1), (39.2, 73.8)]
    assert d.next_vial(vials, -38.0) == front
    assert d.next_vial(vials, -38.0, [front]) != ghost                   # and the ghost is never the target before it
    assert d.next_vial([front, (-30.0, 84.8)], -38.0, [(-30.0, 84.8)]) is None    # beside it: still in the way


def test_numbered_start_says_when_a_found_bottle_is_shut_in():
    m, _, _, run = _number_mission({GRID[0]: 1, (-27.0, 76.0): 2}, [1])
    for y in (28.0, 32.0):
        m.labels.add(GRID[0], [1] * 6, (-37.5, y))
    run()
    assert len(m.surveyed) == 1                          # it went back once to see it from close by, and no farther
    assert m.state == "FAILED" and "stand in the way" in m.detail


def _seen_from(m, vials, seen):
    """The map as it looks from where the robot stands: seen(x of the robot) -> vials."""
    m.ctrl.keepout.confirmed = lambda hits=0: seen(m.nav.pose()[0], list(vials))


def test_numbered_start_looks_along_the_row_before_giving_up():
    """Trials 32, 44 and 59: from vial 1 the far end of the row was not on the map, and the mission ended there."""
    m, _, picked, run = _number_mission({GRID[0]: 1, GRID[1]: 2, GRID[3]: 4}, [4])
    _seen_from(m, [GRID[0], GRID[1], GRID[3]], lambda x, vs: [v for v in vs if abs(v[0] - x) < 40.0])
    run()
    assert m.state == "COMPLETE" and picked == [(4, 4)] and m.surveyed


def test_numbered_start_goes_back_to_a_label_read_only_once():
    """Trial 23: vial 3 was read once, dropped off the map for a moment, and was never looked at again."""
    m, _, picked, run = _number_mission({GRID[0]: 1, GRID[2]: 3}, [3])
    m.labels.add(GRID[2], [3] * 6, (12.5, 28.0))
    gone = lambda x, vs: [v for v in vs if v != GRID[2] or (m.surveyed and abs(x - 12.5) < 6.0)]  # noqa: E731
    _seen_from(m, [GRID[0], GRID[2]], gone)
    run()
    assert picked == [(3, 3)] and abs(m.surveyed[0] - 12.5) < 0.1


def test_numbered_start_looks_along_the_row_before_driving_in_to_the_next_one():
    """Trial 65: vial 1 was not on the map, so the robot drove in to read the 5 behind it and was boxed in."""
    five = (-30.0, 91.0)
    m, _, picked, run = _number_mission({GRID[0]: 1, five: 5, GRID[1]: 2, GRID[2]: 3}, [1])
    _seen_from(m, [GRID[0], five, GRID[1], GRID[2]], lambda x, vs: [v for v in vs if v != GRID[0] or m.surveyed])
    run()
    assert picked == [(1, 1)] and m.surveyed and m.labels.number(five) is None


def test_numbered_start_ends_after_the_whole_row_was_searched():
    m, _, picked, run = _number_mission({GRID[0]: 1, GRID[1]: 2}, [9])
    run(2000)
    assert m.state == "FAILED" and not picked and 1 <= len(m.surveyed) <= 4


def test_a_label_may_be_looked_at_with_the_next_row_mapped_too_near():
    d = DeskRoute(load_config())
    front, back = (13.5, 54.0), (6.9, 63.2)                              # as in trial 32: really 14 cm behind
    assert d.next_vial([front, back], -38.0) != front and d.next_vial([front, back], -38.0, behind=8.0) == front


def test_every_simulated_vial_number_may_be_read():
    """12 is no spot on the workbench map, so its label was refused and what was left of it read as 1."""
    import json
    from pathlib import Path
    cfg = load_config()
    root = Path(__file__).resolve().parent.parent
    maps = [p for p in root.rglob("workbench_map.json") if ".venv" not in p.parts]
    ids = set(json.loads(maps[0].read_text(encoding="utf-8"))["valid_ids"]) | set(cfg["vision"]["extra_vial_numbers"])
    assert set(range(1, 13)) <= ids


# ---------------------------------------------------------------------- back to where the mission started (D48)
def _drive(legs, pose):
    """Where the legs end, and every straight piece driven: [((x, y), (x, y))]."""
    (x, y, h), lines = pose, []
    for kind, goal in legs:
        a = (x, y)
        if kind == "go":
            h = math.degrees(math.atan2(goal[0] - x, goal[1] - y))
            x, y = goal
        elif kind == "face":
            h = goal
        else:
            y = goal
        lines.append((a, (x, y)))
    return (x, y, h), lines


@pytest.mark.parametrize("start", [(0.0, 0.0, 0.0), (-20.0, 5.0, 0.0), (30.0, -10.0, 90.0), (12.5, 28.0, 0.0)])
@pytest.mark.parametrize("x", [-70.0, 70.0])
def test_way_back_ends_where_the_mission_started_and_goes_round_the_vials(start, x):
    d = DeskRoute(load_config())
    end, lines = _drive(d.route_back((x, 143.0, 0.0), GRID, start), (x, 143.0, 0.0))
    assert math.hypot(end[0] - start[0], end[1] - start[1]) < 2.5 and abs((end[2] - start[2] + 180) % 360 - 180) < 5
    for (ax, ay), (bx, by) in lines:
        for vx, vy in GRID:
            t = max(0.0, min(1.0, ((vx - ax) * (bx - ax) + (vy - ay) * (by - ay)) / max(1e-9, (bx - ax) ** 2 + (by - ay) ** 2)))
            assert math.hypot(vx - ax - t * (bx - ax), vy - ay - t * (by - ay)) > 20.0


def test_way_back_special_cases():
    d = DeskRoute(load_config())
    assert d.route_back((1.0, 2.0, 1.0), GRID, (0.0, 0.0, 0.0)) == []              # already there
    assert d.route_back((-70.0, 143.0, 0.0), GRID, (-71.0, 132.0, 0.0))[0] == ("back", 132.0)     # started in this lane
    end, _ = _drive(d.route_back((-70.0, 143.0, 0.0), GRID, (12.5, 60.0, 0.0)), (-70.0, 143.0, 0.0))
    assert end[0] == 12.5 and end[1] < 15.0                                       # started right at a vial: stays off it


def _return_mission(auto, start=(0.0, 0.0, 0.0)):
    from types import SimpleNamespace as NS
    from main.autonomy.mission import Mission
    m, log = _auto_mission(GRID, pose=None)
    at = {"pose": (-70.0, 143.0, 0.0)}
    m.nav = NS(pose=lambda: at["pose"])
    m._finish = lambda *a, **k: Mission._finish(m, *a, **k)
    m.ctrl.light, m._quit = NS(set=lambda s: None), NS(set=lambda: at.update(quit=True))
    m.auto_run, m.start_pose, m.placed, m.target = auto, start, 1, 2
    m.mem = NS(end_run=lambda why: at.update(run=why))

    def step(what):
        at["pose"] = _drive(m.route, at["pose"])[0]
        m.route = []
    m._route_step = step
    return m, log, at


@pytest.mark.parametrize("auto", [True, False])
def test_auto_and_clicked_tasks_end_back_at_the_start(auto):
    m, _, at = _return_mission(auto)
    m._click_end("object placed")
    assert m.state == "RETURN_HOME" and "quit" not in at                 # not over yet
    for _ in range(5):
        if m.state == "RETURN_HOME":
            m._desk_return()
    assert m.state == "COMPLETE" and "back where it started" in m.detail and at["quit"]
    m.state = "IDLE"                                                     # (STOP pressed afterwards)
    assert not m._carries_on()                                           # the next mission has its own start
    assert at["pose"][:2] == (0.0, 0.0)


def test_numbered_start_drives_back_even_if_one_bottle_was_missing():
    m, _, at = _return_mission(True)
    m.targets, m.done = [2, 7], {2}
    m._numbers_done()
    assert m.state == "RETURN_HOME"
    for _ in range(3):
        if m.state == "RETURN_HOME":
            m._desk_return()
    assert m.state == "FAILED" and "7" in m.detail and "back where it started" in m.detail


def test_no_drive_back_without_a_placement_or_with_a_vial_in_the_gripper():
    m, _, _ = _return_mission(True)
    m.placed = 0
    m._finish("no bottles found", ok=False)
    assert m.state == "FAILED"
    m, _, _ = _return_mission(False)
    m.ctrl.holding = 3
    m._click_end("object placed")
    assert m.state == "COMPLETE"


def test_a_blocked_way_back_ends_the_mission_and_says_so():
    m, log, _ = _return_mission(True)
    m._click_end("object placed")
    m.route, m.route_fail = [("back", 0.0)], 3
    m._route_blocked("the drive back was stopped (obstacle)")
    assert m.state == "COMPLETE" and "not all the way back" in m.detail and any("Could not drive" in t for t in log)


def test_start_is_kept_when_a_new_task_interrupts_the_drive_back():
    m, _, at = _return_mission(False)
    m._click_end("object placed")
    assert m._carries_on()                               # the next task still belongs to the same start
    assert m._close_return("a new click task was started") and "object placed" in at["run"]
    assert not m._carries_on()


def test_webots_world_reset_empties_the_plate_spots():
    """The robot waits at its start now, so a reset world does not show in its position."""
    from types import SimpleNamespace as NS
    from main.app import WEBOTS_START_Y, Robot
    d = DeskRoute(load_config())
    d.filled = {700, 714}
    x, y = d.spots[700]
    done = []
    pca = NS(pose=lambda: {"x_cm": 0.5, "y_cm": WEBOTS_START_Y - 1.0, "heading_deg": 1.0},
             vials=lambda: [(x + 0.3, y + WEBOTS_START_Y - 4.0), (-37.5, 120.0)])
    app = NS(webots=True, desk=d, arm=NS(pca=pca), mission=NS(state="COMPLETE"), targeting=NS(clear=lambda: None),
             nav=NS(pose=lambda: (0.0, 0.0, 0.0), set_pose=lambda *a: done.append(a)),
             ctrl=NS(keepout=NS(clear=lambda: done.append("map")), say=lambda *a: None))
    Robot.sync_start_pose(app)
    assert d.filled == {700} and "map" in done           # the vial still standing there keeps its spot
    done.clear()
    Robot.sync_start_pose(app)
    assert not done                                      # nothing changed: left alone


def _carrying(node, asked, vials):
    m, log = _auto_mission(vials, pose=(0.0, 0.0, 0.0), holding=2)
    m.targeting.place = {"node": node} if asked else None
    m.row_node, m.spot_asked, m.target, m.click_mode = node, asked, 2, True
    m.turn_refused = False
    m._route_step = lambda what: None                    # the choice of the spot is tested here, not the driving
    return m, log


def test_a_blocked_spot_the_operator_asked_for_is_asked_about_not_replaced():
    d = DeskRoute(load_config())
    m, _ = _carrying(707, True, GRID)                    # vials stand in front of 707
    m._c_transport({})
    assert m.state == "PAUSED" and m.row_node == 707 and m.ctrl.holding == 2
    near = d.free(GRID, d.spots[707][0], nearest=True)[0]
    assert "707" in m.detail and str(near) in m.detail and "resume" in m.detail


def test_a_spot_the_robot_chose_itself_may_still_change():
    m, _ = _carrying(707, False, GRID)
    m._c_transport({})
    assert m.state != "PAUSED" and m.row_node in (700, 701, 713, 714) and not m.spot_asked


def test_an_asked_spot_with_a_vial_on_it_is_asked_about():
    m, _ = _carrying(700, True, GRID)
    m.route, m.row_target, m.lane_x = [], m.desk.spots[700], 70.0
    m._row_go = lambda *a, **k: (m.row_target, False, "a vial is standing on it")
    for _ in range(4):
        m._c_transport({})
        m.route = m.route or []
    assert m.state == "PAUSED" and m.row_node == 700 and "701" in m.detail
    assert 700 not in m.desk.filled                      # cleared by the operator, it can be used after resuming


def _resume(m):
    m.ctrl.guard, m.ctrl.arm = SimpleNamespace(estop=False), SimpleNamespace(resume=lambda: None)
    m._paused, m._resume_state = threading.Event(), "TRANSPORT"
    assert m.resume()["ok"]


def test_resuming_tries_the_asked_spot_again_and_asks_again():
    vials = list(GRID)
    m, _ = _carrying(707, True, vials)
    m.ctrl.keepout.confirmed = lambda hits=0: list(vials)
    m._c_transport({})
    _resume(m)
    m._c_transport({})
    assert m.state == "PAUSED" and m.row_node == 707     # still blocked: never a silent change
    vials.clear()
    m._row_go = lambda obs, target: (target, False, None)
    _resume(m)
    m._c_transport({})
    assert m.state == "TRANSPORT" and m.row_node == 707 and m.row_target == m.desk.spots[707]


def test_resuming_uses_the_spot_selected_during_the_pause():
    m, _ = _carrying(707, True, GRID)
    m._c_transport({})
    m.targeting.place = {"node": 701}
    _resume(m)
    m._c_transport({})
    assert m.row_node == 701 and m.spot_asked and m.state == "TRANSPORT"


def test_the_printed_spot_number_is_not_a_vial_but_real_ones_on_the_plate_are():
    """Boxes from Webots pictures of spot 709 (2026-12-31): its number and dot were taken for a vial."""
    from main.hardware import webots as wb
    from main.vision.plate_row import PlateRow
    cfg = wb.apply_config(load_config())
    row = PlateRow(cfg, wb.front_camera_p2w(cfg))
    row.dots = lambda frame: [(376.0, 343.0, 900)]
    free = lambda **b: row.first_row(None, [b])[0]["free"]  # noqa: E731
    for box in ([301, 351, 355, 378], [273, 349, 356, 379], [266, 349, 346, 376]):
        assert free(box=box)
        assert free(box=box, kind="ood", ood_source="embedder")     # the same print, turned down by the embedder
        assert not free(box=box, kind="ood")                        # another object, however flat, keeps its spot
    assert not free(box=[320, 110, 430, 370])                       # a standing vial
    assert not free(box=[330, 240, 420, 375])                       # one lying on its side (2.8 cm high)


def _plate_view(*things, ahead=17.0):
    """A drawn picture of the plate: dark, a grid line through the spot, its dot, and `things` ((x0, y0, x1, y1) cm from
    where the vial goes, grey level) lying there. -> (PlateRow, frame, place)"""
    import cv2
    import numpy as np
    from main.hardware import webots as wb
    from main.vision.plate_row import PlateRow
    cfg = wb.apply_config(load_config())
    row = PlateRow(cfg, wb.front_camera_p2w(cfg))
    frame = np.full((480, 640, 3), 52, np.uint8)
    at = lambda x, y: tuple(int(round(v)) for v in row.to_pixel(x, y))  # noqa: E731
    cv2.line(frame, at(0, ahead - 6), at(0, ahead + 20), (150, 150, 150), 3)
    for (x0, y0, x1, y1), grey in things:
        q = [at(x, ahead + y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        cv2.fillPoly(frame, [np.int32(q)], (grey,) * 3)
    cv2.circle(frame, at(0, ahead + row.place_offset_cm()), 9, (60, 130, 70), -1)
    return row, frame, (0.0, ahead)


def test_plate_pixels_map_back_and_forth():
    row, _, _ = _plate_view()
    assert row.to_plate(*row.to_pixel(3.0, 21.0)) == pytest.approx((3.0, 21.0), abs=1e-6)


def test_a_vial_lying_where_the_next_one_goes_takes_the_spot_without_any_detection():
    row, frame, place = _plate_view()
    assert row.bare(frame, place, (0.0, 1.0)) is True and row.first_row(frame)[0]["free"]
    for lying in ([((-3.6, -1.4, -2.2, 1.4), 22), ((1.0, -1.4, 2.4, 1.4), 150)],      # cap and label, glass unseen
                  [((2.4, -1.4, 3.8, 1.4), 22)]):                                      # only its cap reaches in
        row, frame, place = _plate_view(*lying)
        assert row.bare(frame, place, (0.0, 1.0)) is False
        spot = row.first_row(frame)[0]
        assert not spot["free"] and spot["bare"] is False


def test_too_close_to_see_where_the_vial_goes_is_not_called_bare():
    row, frame, place = _plate_view(ahead=12.5)
    assert row.bare(frame, place, (0.0, 1.0)) is None
    assert row.first_row(frame)[0]["free"]               # the dot alone is no reason to refuse: see _row_ready


def _at_the_plate(looks):
    """A carrying mission standing where the arm reaches the spot; `looks`: what the camera says there, in turn."""
    m, _ = _carrying(700, True, GRID)
    m.row_target, m._plate = m.desk.spots[700], lambda: SimpleNamespace(reads_numbers=lambda: True)
    pulses = []
    m._pulse, m.drive_cfg = lambda d, ms, **k: pulses.append(d), {"forward_cm_per_s": 20.0}

    def drive(obs, world, rechoose):
        bare = looks.pop(0)
        m.row_confirmed_t, m.row_read = time.time(), world
        if bare:
            m.row_bare = world
        return world, True, None
    m._row_drive = drive
    return m, pulses


def test_it_backs_up_to_look_before_setting_a_vial_down_unseen():
    m, pulses = _at_the_plate([None, True])
    _, arrived, why = m._row_go({}, m.row_target)
    assert not arrived and why is None and pulses == ["back"] and not m._row_ready()
    _, arrived, _ = m._row_go({}, m.row_target)
    assert arrived and m._row_ready() and pulses == ["back"]
    m.row_bare = (m.row_target[0] + 10.0, m.row_target[1])
    assert not m._row_ready()                            # the neighbouring spot was bare, not this one


def test_a_spot_never_seen_bare_is_never_used():
    m, pulses = _at_the_plate([None] * 5)
    for _ in range(5):
        _, arrived, _ = m._row_go({}, m.row_target)
    assert arrived and pulses == ["back", "back"] and not m._row_ready()


def test_a_spot_that_cannot_be_seen_free_is_asked_about():
    m, _ = _carrying(700, True, GRID)
    m.route, m.row_target, m.lane_x = [], m.desk.spots[700], 70.0
    m._row_go = lambda obs, world: (world, True, None)
    m.row_confirmed_t = 0.0                              # its dot is hidden by whatever lies there
    m._plate = lambda: SimpleNamespace(reads_numbers=lambda: True)
    for _ in range(10):
        if m.state != "PAUSED":
            m._c_transport({})
    assert m.state == "PAUSED" and m.ctrl.holding == 2 and "700" in m.detail and "701" in m.detail


# ---- which spot is it? The numbers printed beside the dots
def _numbered_view(x, y, heading=0.0, hide=()):
    """The plate's print as the front camera of a robot at odometry (x, y) sees it, drawn from the artwork. `hide`: nodes
    whose number is covered. -> (PlateRow, frame, desk)"""
    import json

    import cv2
    import numpy as np
    from main.autonomy.keepout import VialKeepOut
    from main.hardware import webots as wb
    from main.vision.plate_row import ROOT, PlateRow, odom_to_arm
    cfg = wb.apply_config(load_config())
    row, desk = PlateRow(cfg, wb.front_camera_p2w(cfg)), DeskRoute(cfg)
    ahead = VialKeepOut(cfg).c["base_axis_ahead_cm"]
    art = cv2.imread(str(ROOT / "data/assets/workbench-format-engraved.png"), cv2.IMREAD_UNCHANGED)
    m = json.loads((ROOT / "data/workbench_map.json").read_text())
    su, sv = art.shape[1] / m["image_size"]["width"], art.shape[0] / m["image_size"]["height"]
    pic = np.where(art[..., 3:] > 128, art[..., :3], 52).astype(np.uint8)
    at = {n["id"]: (n["u"] * su, n["v"] * sv) for n in m["nodes"]}
    for n in hide:
        u, v = (int(q) for q in at[n])
        cv2.rectangle(pic, (u - 60, v + 6), (u - 8, v + 34), (20, 20, 20), -1)
    src = [at[n] for n in (714, 700)] + [(at[n][0], at[n][1] - 2 * m["grid"]["dy_px"] * sv) for n in (700, 714)]
    odo = [desk.spots[n] for n in (714, 700)] + [(desk.spots[n][0], desk.spots[n][1] + 20.0) for n in (700, 714)]
    plate = [odom_to_arm((x, y, heading), q, ahead) for q in odo]
    hc, cy = row.c["cam_height_cm"], row.c["cam_ahead_cm"]
    k = (hc - row.c["plate_z_cm"]) / hc
    A = cv2.getPerspectiveTransform(np.float32(src), np.float32(plate)).astype(float)
    lift = np.array([[1 / k, 0, 0], [0, 1 / k, cy - cy / k], [0, 0, 1.0]])
    M = np.linalg.inv(np.asarray(row.p2w.H, float)) @ lift @ A
    return row, cv2.warpPerspective(pic, M, (640, 480), flags=cv2.INTER_AREA, borderValue=(52, 52, 52)), desk


@pytest.mark.parametrize("node", range(700, 715))
def test_every_spot_is_told_by_its_printed_number(node):
    for dx, y, h in ((0.0, 128.0, 0.0), (3.0, 134.0, 3.0), (-2.0, 141.0, -3.0)):
        x = DeskRoute(load_config()).spots[node][0]
        row, frame, desk = _numbered_view(x + dx, y, h)
        spots = row.first_row(frame)
        got = row.identify(frame, spots, h)
        assert got and len(got) == len(spots) and node in got
        for s, n in zip(spots, got):
            from main.vision.plate_row import arm_to_odom
            assert arm_to_odom((x + dx, y, h), s["xy"], 6.2)[0] == pytest.approx(desk.spots[n][0], abs=2.0)


def test_a_covered_number_is_told_from_its_neighbours_and_nothing_is_guessed():
    row, frame, _ = _numbered_view(0.0, 128.0, hide=(707,))
    assert 707 in row.identify(frame, row.first_row(frame))
    row, frame, _ = _numbered_view(0.0, 128.0, hide=range(700, 715))
    spots = row.first_row(frame)
    assert spots and row.identify(frame, spots) == []


def test_far_off_one_number_alone_is_not_trusted():
    """Backing away from the plate, 60 cm from the spots, three missions read the wrong numbers (Webots, 2027-01-01)."""
    import numpy as np
    at = lambda x, y: {"xy": (x, y), "place": (x, y - 4.3)}  # noqa: E731
    row, frame, _ = _numbered_view(0.0, 128.0)
    row._number_scores = lambda f, xy, n: np.eye(15)[7 - round(xy[0] / 10.0)]
    assert row.identify(frame, [at(0.0, 40.0)]) == [707]                         # close by, one is enough
    assert row.identify(frame, [at(0.0, 53.8)]) == []
    assert row.identify(frame, [at(0.0, 53.8), at(10.0, 53.8)]) == [707, 706]
    assert row.identify(frame, [at(0.0, 60.0), at(10.0, 60.0)]) == []


def test_numbers_that_would_move_the_robot_half_a_metre_are_not_believed():
    ko = VialKeepOut(load_config())
    ko.moved((0, 0, 0), "forward", 40.0)
    dots = _dots(ko, (0.0, 128.0, 0.0), (0.0, 10.0))
    for _ in range(3):
        assert ko.relocalize_plate(dots, (0.0, 128.0, 0.0), ROW, known=[(60.0, 166.5), (70.0, 166.5)]) is None


def test_read_numbers_put_a_pose_right_that_is_a_whole_spot_off():
    ko = VialKeepOut(load_config())
    ko.moved((0, 0, 0), "forward", 40.0)
    true, odo = (10.0, 128.0, 2.0), (1.0, 126.0, 0.0)            # mission 22, 2026-12-31: 9 cm off
    dots = _dots(ko, true, (0.0, 10.0, 20.0))
    known = [(0.0, 166.5), (10.0, 166.5), (20.0, 166.5)]
    assert ko.relocalize_plate(dots, odo, ROW, known=known) is None              # one frame is not enough
    assert ko.relocalize_plate(dots, odo, ROW, known=known) == pytest.approx(true, abs=0.1)
    ko = VialKeepOut(load_config())
    ko.moved((0, 0, 0), "forward", 40.0)
    one = [_dots(ko, (10.0, 128.0, 0.0), (10.0,))[0]]            # a single one moves it
    ko.relocalize_plate(one, odo, ROW, known=known[1:2])
    assert ko.relocalize_plate(one, odo, ROW, known=known[1:2]) == pytest.approx((10.0, 128.0, 0.0), abs=0.1)


def test_a_rod_mapped_as_a_vial_while_off_course_is_dropped():
    desk, ko = DeskRoute(load_config()), VialKeepOut(load_config())
    ko.is_rod = desk.is_rod
    ko.vials = [{"x": x, "y": y} for x, y in ((66.7, 159.9), (37.5, 52.0), (70.0, 162.2))]
    ko.off_by(9.3, 0.2, placed=[(70.0, 162.2)])                  # the rod at 76.55; a vial on the desk; one just placed
    assert [v["x"] for v in ko.vials] == [37.5, 70.0]


def _arriving(believed, true_x, node=706):
    """A carrying mission in front of the plate that believes it stands at `believed`, but stands at `true_x`."""
    m, _ = _carrying(node, True, [])
    row, frame, desk = _numbered_view(true_x, 134.0)
    m.targeting.p2w, m._plate_row = row.p2w, row
    m.feed = SimpleNamespace(frame=frame)
    m.full_cfg, m.nav = load_config(), SimpleNamespace(pose=lambda: (believed, 134.0, 0.0))
    m.route, m.row_target, m.lane_x = [], m.desk.spots[node], m.desk.spots[node][0]
    m._row_edge = lambda: None
    m._drive_with_limit = lambda *a, **k: {"ok": True, "reason": "time"}
    m._row_plate_zone, m._upright_reach = lambda spots: None, lambda: 12.5
    m._turn_to, m.state, m._approach_ms = lambda deg: True, "TRANSPORT", lambda cm: 100.0
    return m


def test_the_neighbouring_spot_is_not_taken_for_the_one_asked_for():
    x = DeskRoute(load_config()).spots[706][0]
    m = _arriving(x, x)
    m._row_drive({}, m.row_target)
    assert m._row_number_read(m.row_target) and m.row_confirmed_t > 0
    m = _arriving(x, x - 10.0)                                   # it stands in front of 707
    m.row_confirmed_t = 0.0
    for i in range(8):
        world, arrived, why = m._row_drive({}, m.row_target)
        assert not arrived and m.row_confirmed_t == 0.0 and not m._row_number_read(world)
    assert "707" in why


def test_the_way_is_planned_again_once_the_numbers_show_it_is_off_course():
    x = DeskRoute(load_config()).spots[706][0]
    m = _arriving(x, x - 10.0)
    m.row_bare = m.row_target
    m.nav.pose = lambda: (x - 10.0, 134.0, 0.0)                  # as app.py does, from the numbers
    m.off_course(-10.0)
    m._desk_transport({}, "bottle 2")
    assert m.route and m.row_node == 706 and m.row_bare is None and not m.row_replan
