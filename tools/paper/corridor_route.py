#!/usr/bin/env python3
"""Prototype: reach every front-row spot by moving the vials back and driving between them and the plate.

With the vials' last row 74 cm from the plate there is room to turn. A spot whose own lane is blocked is reached up a
side lane, along the corridor in front of the plate, then straight in; the way home is the same in reverse. Used only by
tools/paper/mission_trials.py --condition corridor. Nothing in main/ is changed.
Run directly for the geometry of a layout:  .venv/bin/python tools/paper/corridor_route.py
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.autonomy.desk_route import DeskRoute  # noqa: E402

OLD_ROWS = (120.0, 145.0, 170.0)      # world y of the three vial rows today (cm from the desk's front edge)
ROWS = (96.0, 112.0, 127.0)           # prototype: about 15 cm apart and farther from the plate (sim_corridor: 18 cm). The first try, today's rows moved
                                      # 30 cm back (sim_corridor_v1), left too little room at both ends of the block
INWARD_CM = 7.0                       # the two back rows stand this much nearer the middle of the desk, so that no vial is straight
                                      # behind a front one: the detector drew one box round such a column, and once the 6
                                      # behind vial 2 was read as vial 2's label
GRASP_UP_CM = 0.4                     # grip this much higher: all five cap contacts came just after the lift, when the gripper
                                      # carrier has only 6 mm to the cap
LOOK_CM = (47.0, 43.5, 40.0, 36.5, 45.2, 41.7, 38.2)      # label viewing distances: three more than in mission.py, because some
                              # views give no usable box. A number still has to be read clearly from two of them
SIDE_X = 64.0                 # centre of the side lanes
PLATE_ROOM = 29.0             # corridor centre line <-> plate edge. With 21 the robot passed 27 cm from the vial it had just put
                              # down, and the keep-out rightly refused to turn there (6 of 13 trips home, sim_corridor)
HOP_CM = 25.0                 # longest sideways drive before the robot faces the plate again: the vials behind it are out
                              # of sight, and only the plate's marks keep their uncertainty (and so the clearance) small.
                              # With 35 (and 31 above) the turn back to the plate was refused in 5 of 90 missions


def new_y(y):
    """Where a vial standing at world y today goes in the prototype layout (keeping its offset from the row)."""
    i = min(range(3), key=lambda k: abs(OLD_ROWS[k] - y))
    return ROWS[i] + y - OLD_ROWS[i]


def new_x(x, y):
    """The same for its x: the back rows are staggered."""
    return x if y < (OLD_ROWS[0] + OLD_ROWS[1]) / 2 else x - math.copysign(INWARD_CM, x)


class CorridorRoute(DeskRoute):
    pose = None               # callable -> (x, y, heading), set by the trial

    @property
    def corridor_y(self):
        return self.row_y - self.row_in - PLATE_ROOM

    def _last(self, vials):
        return max((v[1] for v in self.on_desk(vials)), default=-99.0)

    def corridor_open(self, vials):
        return self.corridor_y - self._last(vials) >= self.lane

    def _direct(self, node, vials):
        return super().lane_x(node, vials)

    def _across(self, x0, x1):
        """Legs along the corridor from x0 to x1 in hops, facing the plate after each."""
        n = max(1, math.ceil(abs(x1 - x0) / HOP_CM))
        return [leg for i in range(1, n + 1) for leg in (("go", (x0 + (x1 - x0) * i / n, self.corridor_y)), ("face", 0.0))]

    def _behind(self, pose, vials):
        """Is the robot between the vials and the plate?"""
        return pose[1] > self._last(vials) + self.half_w and self.corridor_open(vials)

    def lane_x(self, node, vials):
        x, why = self._direct(node, vials)
        if x is None and "vials" in (why or "") and self.corridor_open(vials):
            return super().lane_x(node, [])
        return x, why

    def _blocked(self, x, vials):
        return any(abs(v[0] - x) < self.lane for v in self.on_desk(vials))

    def front_y(self, vials):
        if self.pose is not None and self._behind(self.pose(), vials) and self._blocked(self.pose()[0], vials):
            return self.corridor_y
        return super().front_y(vials)

    def back_x(self, px, vials):
        return px if self.pose is not None and self._behind(self.pose(), vials) else super().back_x(px, vials)

    def route(self, pose, x, vials):
        if not self._blocked(x, vials) or not self.corridor_open(vials):
            return super().route(pose, x, vials)
        px, py, _ = pose
        yc = self.corridor_y
        if self._behind(pose, vials):
            if abs(px - x) <= 5.0:
                return []
            return ([("back", yc)] if py > yc + 6.0 else []) + self._across(px, x)
        side = math.copysign(SIDE_X, x if abs(x) > 5.0 else px)        # the middle spot: the side the robot is on
        y = DeskRoute.front_y(self, vials)
        look = [("face", (-1.0 if side > 0 else 1.0) * float(self.c["look_deg"])), ("face", 0.0)]
        return ([("back", y)] if py > y + 3.0 else []) + [("go", (side, min(y, py)))] + look + [
            ("go", (side, yc)), ("face", 0.0)] + self._across(side, x)

    def _out(self, pose, vials):
        """Legs out of the corridor to a side lane, facing the plate. -> (legs, pose after them)"""
        px, py, _ = pose
        # also from the outermost lanes: reversing down one drifted outward, and the turn at its foot met the table edge
        if not (self._behind(pose, vials) and (self._blocked(px, vials) or abs(px) > SIDE_X + 4.0)):
            return [], pose
        side, yc = (SIDE_X if px >= 0 else -SIDE_X), self.corridor_y
        return ([("back", yc)] if py > yc + 2.0 else []) + self._across(px, side), (side, yc, 0.0)

    def retreat(self, pose, vials):
        """A turn or drive in the corridor was refused: reverse to the side lane it came from, where there is room to turn,
        look back at the vials, and try again with their places seen afresh."""
        px, _, h = pose
        s = math.sin(math.radians(h))
        if not self._behind(pose, vials) or abs(s) < 0.7:        # only while it stands sideways
            return []
        side = -math.copysign(SIDE_X, s)                         # it came from behind its back
        if abs(px - side) <= 4.0:
            return []
        block = [v for v in self.on_desk(vials) if v[1] > self._last(vials) - 8.0]
        nearest = min(block, key=lambda v: abs(v[0] - side))
        look = math.degrees(math.atan2(nearest[0] - side, nearest[1] - self.corridor_y)) % 360.0
        return [("face", 90.0 if s > 0 else 270.0), ("rev", side), ("face", 0.0), ("face", look), ("face", 0.0)]

    def route_home(self, pose, vials, x=0.0):
        legs, p = self._out(pose, vials)
        y = DeskRoute.front_y(self, vials)
        return legs + ([("back", y)] if p[1] > y + 3.0 else []) + [("go", (x, min(y, p[1]))), ("face", 0.0)]

    def route_back(self, pose, vials, start):
        legs, p = self._out(pose, vials)
        if not legs:
            return super().route_back(pose, vials, start)
        keep, self.pose = self.pose, None                    # plan the rest as seen from the side lane
        try:
            return legs + super().route_back(p, vials, start)
        finally:
            self.pose = keep


if __name__ == "__main__":
    cfg = json.loads((ROOT / "config.json").read_text())
    old, new = DeskRoute(cfg), CorridorRoute(cfg)
    grid = [(x, y - 45.0) for y in (120.0, 145.0, 170.0) for x in (-37.5, -12.5, 12.5, 37.5)]        # start at y = 45
    back = [(new_x(x, y + 45.0), new_y(y + 45.0) - 45.0) for x, y in grid]
    print("today      ", sorted(old.free(grid, 0.0)))
    print("moved, same planner", sorted(old.free(back, 0.0)))
    print("moved, corridor    ", sorted(new.free(back, 0.0)))
    print("corridor centre to last vial row", round(new.corridor_y - new._last(back), 1), "cm; smallest allowed", round(new.lane, 1))
    print("route to 707", new.route((0.0, 0.0, 0.0), new.lane_x(707, back)[0], back))
    print("way home    ", new.route_back((0.0, new.row_y - 23.0, 0.0), back, (0.0, 0.0, 0.0)))
