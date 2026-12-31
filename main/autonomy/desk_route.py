"""Where things are on the workbench, and the way round the vials to the raised plate (D46).

The odometry frame starts at the robot's start pose (heading 0 = facing the plate), so a measured start pose
(`mission.desk`) ties it to the workbench map: the plate's front row (nodes 700-714) is a line of known points. The
robot no longer has to turn on the spot to look for the plate, and a node clicked on the map is a real destination.

The way there is an L round the outside of the vials, never between them (the grid gaps are 25 cm, the robot is
21.4 cm wide): back out the way it came in, drive sideways in front of the vials, then straight up a free lane to the
spot. A spot whose lane is not free of vials cannot be reached: behind the grid there is no room to turn.

This only PLANS. Every pulse is still checked by the vial keep-out (keepout.py).
"""
import json
import math
from pathlib import Path

DEFAULTS = {
    "enabled": True,
    "start_x_cm": 0.0,            # chassis centre at the start pose, in the map's x (+ right, facing the plate)
    "start_to_row_cm": 166.5,     # chassis centre at the start pose -> the line of the front-row dots
    "half_width_cm": 90.0,        # half the desk's width
    "edge_margin_cm": 9.0,        # robot side <-> desk side edge (and the held vial <-> the plate's rods)
    "back_limit_cm": -20.0,       # never plan nearer the rear desk edge than this (odometry y)
    "lane_margin_cm": 7.0,        # driving error allowed for beside a lane, on top of the keep-out clearance
                                  # (Webots 2026-12-22: 3.5-7 cm of drift; with 7 cm to spare the keep-out stopped it)
    "arm_side_cm": 3.0,           # the lane may be this far beside the spot: the arm reaches sideways (more brings the
                                  # bumper to the plate's edge)
    "rod_x_cm": [-76.55, 76.55],  # the plate's front support rods, seen as vials by the detector...
    "rod_behind_edge_cm": 4.0,    # ...this far behind the plate's front edge
    "front_gap_cm": 65.0,         # drive sideways this far in front of the nearest vial row (the camera, 60 deg wide,
                                  # must still see vials from the foot of the lane: they correct the odometry)
    "look_deg": 15.0,             # at the foot of the lane, first look this far toward the vials
}


class DeskRoute:
    def __init__(self, cfg, nodes=None):
        self.c = dict(DEFAULTS, **((cfg.get("mission") or {}).get("desk") or {}))
        ko = dict((cfg.get("safety") or {}).get("vial_keepout") or {})
        self.half_w = float(ko.get("half_width_cm", 10.7))
        self.clear = float(ko.get("clearance_cm", 3.0)) + float((cfg.get("mission") or {}).get("vial_radius_cm", 1.4))
        self.row_in = float(((cfg.get("mission") or {}).get("plate_row") or {}).get("row_in_cm", 10.8))
        self.row_y = float(self.c["start_to_row_cm"])
        self.filled = set()                                  # nodes this session has put a vial on
        if nodes is None:
            p = Path(__file__).resolve().parents[2] / "data" / "workbench_map.json"
            nodes = json.loads(p.read_text(encoding="utf-8"))["nodes"] if p.exists() else []
        self.node_x = {int(n["id"]): float(n["x_cm"]) for n in nodes if n.get("x_cm") is not None}
        self.spots = {i: (x - float(self.c["start_x_cm"]), self.row_y) for i, x in self.node_x.items()
                      if 700 <= i <= 714}

    # ------------------------------------------------------------------ spots
    @property
    def lane(self):
        """Smallest distance between a lane's centre line and a vial's axis."""
        return self.half_w + self.clear + float(self.c["lane_margin_cm"])

    def on_desk(self, vials):
        """The vials standing in front of the plate (those on it do not block a lane)."""
        return [v for v in vials if v[1] < self.row_y - self.row_in - 1.0]

    def lane_x(self, node, vials):
        """Odometry x of the lane for this spot: straight in front of it, or a little beside it for more room to
        the vials on the desk (the arm then reaches sideways). -> (x, None) or (None, why not)."""
        x, side = self.spots[node][0], float(self.c["arm_side_cm"])
        room = float(self.c["half_width_cm"]) - self.half_w - float(self.c["edge_margin_cm"])
        near = [vx for vx, _ in self.on_desk(vials)]
        taken = [self.spots[n][0] for n in self.filled if n != node]
        why, best = "too close to the side of the desk", None
        for i in range(int(2 * side) + 1):                   # 0, 0.5, -0.5, 1, -1 ...
            for o in ((0.5 * i, -0.5 * i) if i else (0.0,)):
                if abs(x + o + float(self.c["start_x_cm"])) > room:
                    continue
                gap = min((abs(vx - x - o) for vx in near), default=99.0)
                if gap < self.lane:
                    why = why if "beside" in why else "vials stand in the way"
                elif abs(o) > 2.0 and any(0 < (t - x) * (1 if o > 0 else -1) < 12.0 for t in taken):
                    why = "the vial on the spot beside it is in the arm's way"
                elif best is None or min(gap, self.lane + 6.0) > best[0]:
                    best = (min(gap, self.lane + 6.0), x + o)
        if best is not None:
            return best[1], None
        return None, why

    def why_not(self, node, vials):
        """Why the robot cannot put a vial on this spot, or None."""
        return "already has a vial" if node in self.filled else self.lane_x(node, vials)[1]

    def free(self, vials, near_x, nearest=False):
        """Reachable spots, best first: roomy lanes, then the nearest to x (`nearest`: only by distance)."""
        ok = [n for n in self.spots if self.why_not(n, vials) is None]
        if nearest:
            return sorted(ok, key=lambda n: abs(self.spots[n][0] - near_x))
        # lanes with plenty of room beside the vials first (the robot must also reverse out of them), then the nearest
        room = lambda n: min((abs(vx - self.lane_x(n, vials)[0]) for vx, _ in self.on_desk(vials)), default=99.0)
        return sorted(ok, key=lambda n: (room(n) < self.lane + 6.0, abs(self.spots[n][0] - near_x)))

    def resolve(self, x, vials):
        """The spot at odometry x, moved to the nearest reachable one if needed. -> (node, asked node, why moved)"""
        if not self.spots:
            return None, None, "the workbench map has no front-row spots"
        asked = min(self.spots, key=lambda n: abs(self.spots[n][0] - x))
        why = self.why_not(asked, vials)
        if why is None:
            return asked, asked, None
        ok = self.free(vials, self.spots[asked][0], nearest=True)
        return (ok[0] if ok else None), asked, why

    def off_desk(self, x, y, slack=4.0):
        """Beyond the desk's sides: nothing can stand there (the detector takes floor tiles past the edge for vials)."""
        return abs(x + float(self.c["start_x_cm"])) > float(self.c["half_width_cm"]) + slack

    def is_rod(self, x, y, width):
        """Is a sighting at odometry (x, y) one of the plate's support rods? They stand at known places, are located up
        to 12 cm short, and look less than half as wide as a vial (`width` = apparent width / a vial's). A real vial
        standing there is wide enough to be kept."""
        ry = self.row_y - self.row_in + float(self.c["rod_behind_edge_cm"])
        return width < 0.7 and y > ry - 16.0 and any(
            abs(x + float(self.c["start_x_cm"]) - rx) < 7.0 for rx in self.c["rod_x_cm"])

    def pose_from_edge(self, edge, base_ahead):
        """(heading, odometry y, their errors in deg and cm) of the robot from the plate's front edge as measured
        (plate_row.refine_edge; errors: Webots, 2026-12-22, 0.4 deg up to 1.1 m, 1-2 deg beyond), or None."""
        if edge is None:
            return None
        h = -math.degrees(math.atan2(*edge["n"]))
        near = edge["dist"] < 110.0
        return (h % 360.0, self.row_y - self.row_in - edge["dist"] - base_ahead * math.cos(math.radians(h)),
                0.5 if near else 1.5, 1.0 if near else 2.0)

    # ------------------------------------------------------------------ route
    def back_x(self, px, vials):
        """Where to steer while reversing beside the vials: the nearest x (within 8 cm) with plenty of room to them."""
        room = float(self.c["half_width_cm"]) - self.half_w - float(self.c["edge_margin_cm"])
        near = [v[0] for v in self.on_desk(vials)]
        gap = lambda x: min(self.lane + 6.0, min((abs(vx - x) for vx in near), default=99.0))
        # never nearer to the desk's side than the lanes are: 2 deg off over the 120 cm back put the robot 5 cm farther
        # out, and its front corner reached the table edge when it turned at the end (Webots, 2026-12-22)
        x0 = float(self.c["start_x_cm"])
        inside = max(-room - x0, min(room - x0, px))
        xs = [inside] + [x for x in (px + 0.5 * i for i in range(-16, 17)) if abs(x + x0) <= room]
        return max(xs, key=lambda x: (round(gap(x), 1), -abs(x - px)))

    def front_y(self, vials):
        """Odometry y of the free strip in front of the vials."""
        ys = [v[1] for v in self.on_desk(vials)]
        return max(float(self.c["back_limit_cm"]), (min(ys) if ys else self.row_y - 90.0) - float(self.c["front_gap_cm"]))

    def _clear_line(self, a, b, vials):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n2 = dx * dx + dy * dy
        for vx, vy in self.on_desk(vials):
            t = 0.0 if n2 < 1e-9 else max(0.0, min(1.0, ((vx - a[0]) * dx + (vy - a[1]) * dy) / n2))
            if math.hypot(vx - a[0] - t * dx, vy - a[1] - t * dy) < self.lane:
                return False
        return True

    def route(self, pose, x, vials):
        """Legs from `pose` to the foot of the lane at `x`: [("back", y)] = reverse until odometry y, ("go", (x, y))
        = turn to and drive to. An empty list: go straight on to the spot."""
        px, py, _ = pose
        end = (x, self.row_y - 25.0)
        off = math.degrees(math.atan2(x - px, max(1.0, end[1] - py)))
        if end[1] - py > 0 and abs(off) <= 15.0 and self._clear_line((px, py), end, vials):
            return []
        y = self.front_y(vials)
        legs = [("back", y)] if py > y + 3.0 else []
        desk = self.on_desk(vials)
        look = []
        if desk:                                             # a look at the vials puts the pose right before the lane
            side = 1.0 if sum(v[0] for v in desk) / len(desk) > x else -1.0
            look = [("face", side * float(self.c["look_deg"]))]
        return legs + [("go", (x, min(y, py)))] + look + [("face", 0.0)]

    def survey_xs(self, near_x):
        """Where to stand in front of the vials to see all of the front row from close by, nearest first."""
        room = float(self.c["half_width_cm"]) - self.half_w - float(self.c["edge_margin_cm"])
        x0 = float(self.c["start_x_cm"])
        return sorted((x - x0 for x in (-45.0, -15.0, 15.0, 45.0) if abs(x) <= room), key=lambda x: abs(x - near_x))

    def retreat(self, pose, vials):
        """Legs out of a place where a turn was refused, to where the vials can be seen again. None here: these routes
        only turn in front of the vials (tools/paper/corridor_route.py turns behind them too)."""
        return []

    def route_home(self, pose, vials, x=0.0):
        """Legs back to the free strip in front of the vials, at `x` (0 = the start position), facing the plate."""
        y = self.front_y(vials)
        return ([("back", y)] if pose[1] > y + 3.0 else []) + [("go", (x, min(y, pose[1]))), ("face", 0.0)]

    def route_back(self, pose, vials, start):
        """Legs from `pose` to the pose a mission started from (x, y, heading), round the vials: reverse out of the
        lane, sideways in front of the vials (or behind the start's own line, if that is farther back), turn as it
        stood. A start that vials now stand close to is only driven to as near as the free strip in front of them."""
        (px, py, ph), (sx, sy, sh) = pose, start
        off = lambda a, b: abs((a - b + 180.0) % 360.0 - 180.0)
        if math.hypot(px - sx, py - sy) < 5.0:
            return [] if off(ph, sh) <= 5.0 else [("face", sh)]
        y = max(float(self.c["back_limit_cm"]), min(sy, self.front_y(vials)))
        if abs(px - sx) <= 6.0 and sy > y and py > sy and off(ph, 0.0) < 12.0:
            return [("back", sy), ("face", sh)]              # it started in this same lane
        legs = [("back", y)] if py > y + 3.0 else []
        y = min(y, py)
        legs += [("go", (sx, y)), ("face", 0.0)]
        if sy < y - 2.0:
            legs.append(("back", sy))
        elif sy > y + 2.0 and self._clear_line((sx, y), (sx, sy), vials):
            legs.append(("step", sy))
        return legs + ([("face", sh)] if off(sh, 0.0) > 5.0 else [])

    def next_vial(self, vials, near_x, tried=(), behind=10.0):
        """The vial to fetch next: one the robot can drive to straight from the front with room on both sides, the
        front rows first, then the nearest to `near_x`. `tried` = positions already gone to; `behind` = a vial to the
        side this much farther back is not in the way (less is enough to only look at a label). The bumper stops 7 cm short
        of the vial it fetches; with 12 a vial really 13 cm behind, mapped 11.3, shut one in (trial 135). -> (x, y) or None."""
        desk, ok = self.on_desk(vials), []
        room = float(self.c["half_width_cm"]) - self.half_w - 3.0
        for v in desk:
            if abs(v[0] + float(self.c["start_x_cm"])) > room or any(math.hypot(v[0] - t[0], v[1] - t[1]) < 8.0 for t in tried):
                continue
            # Straight behind it (7 cm or more) is not beside it: the next row's vial, its foot hidden by this one's cap,
            # is mapped 9 cm behind instead of 25, and two reachable bottles were passed over for it (Webots, D47).
            # The robot stops short of `v` anyway, and the keep-out still checks every drive against all of them.
            # Nearer than 5 cm it is the same vial entered twice (merge_cm of the keep-out): it shut itself in (trial 47).
            if all(math.hypot(o[0] - v[0], o[1] - v[1]) < 5.0 or o[1] > v[1] + behind or (o[1] >= v[1] + 7.0 and abs(o[0] - v[0]) <= 4.0)
                   or abs(o[0] - v[0]) >= self.half_w + self.clear + 3.0 for o in desk):
                ok.append(v)
        return min(ok, key=lambda v: (round(v[1] / 12.0), abs(v[0] - near_x)), default=None)
