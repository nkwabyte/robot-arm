"""Navigation: dead-reckoned pose, ultrasonic occupancy grid and A* path planning.

No ArUco / floor markers: the pose is integrated from the commanded (and executed) drive pulses, so it drifts
over time. That is acceptable for what it is used for - planning short detours around obstacles, returning to
the start area, and placing objects on the dashboard map. Vision (bearing to the target) still does the final
alignment, so drift never decides where the gripper goes.

Frame: origin = where the robot was when the program (or the last "set home") started; +y = forward at that
moment; heading 0 = +y, a right turn increases the heading (same as the simulator).
"""
import heapq
import math
import threading

import numpy as np


class Navigator:
    def __init__(self, cfg):
        n = cfg.get("navigation", {})
        self.cell = float(n.get("cell_cm", 5.0))
        self.size = int(n.get("grid_cells", 120))             # 120 x 5 cm = 6 m square
        self.inflate_cm = float(n.get("inflate_cm", 14.0))    # robot half-width + margin
        self.max_range = float(n.get("max_sensor_cm", 150.0))
        self.decay = float(n.get("decay", 0.97))
        self.cone_deg = float(n.get("sonar_half_angle_deg", 10.0))
        self.depth_cm = float(n.get("obstacle_depth_cm", 12.0))   # an echo marks this much BEHIND the surface too
        self.grid = np.zeros((self.size, self.size), np.float32)   # 0 free .. 1 occupied (log-odds-ish evidence)
        self.x = self.y = 0.0
        self.heading = 0.0
        self.lock = threading.Lock()
        self.path = []                                          # last planned path (world cm) for the dashboard
        self.trail = []

    # ------------------------------------------------------------------ pose
    def set_home(self):
        with self.lock:
            self.x = self.y = self.heading = 0.0
            self.grid[:] = 0
            self.path, self.trail = [], []

    def set_pose(self, x, y, heading):
        """Corrected pose (landmarks, see VialKeepOut.relocalize; or the operator put the robot somewhere else)."""
        with self.lock:
            self.x, self.y, self.heading = float(x), float(y), float(heading) % 360.0

    def moved(self, direction, cm=0.0, deg=0.0):
        with self.lock:
            if direction in ("left", "right"):
                self.heading = (self.heading + (deg if direction == "right" else -deg)) % 360.0
            else:
                d = cm if direction == "forward" else -cm
                a = math.radians(self.heading)
                self.x += d * math.sin(a)
                self.y += d * math.cos(a)
                self.trail = (self.trail + [(round(self.x, 1), round(self.y, 1))])[-300:]

    def pose(self):
        with self.lock:
            return self.x, self.y, self.heading

    # ------------------------------------------------------------------ grid
    def _cell(self, x, y):
        h = self.size // 2
        return int(round(x / self.cell)) + h, int(round(y / self.cell)) + h

    def _world(self, i, j):
        h = self.size // 2
        return (i - h) * self.cell, (j - h) * self.cell

    def _inside(self, i, j):
        return 0 <= i < self.size and 0 <= j < self.size

    def add_range(self, dist_cm, rel_bearing=0.0):
        """One ultrasonic reading along the current heading: free cells up to the echo, an obstacle at the echo."""
        if dist_cm is None or dist_cm <= 0:
            return
        with self.lock:
            a = math.radians(self.heading + rel_bearing)
            s, c = math.sin(a), math.cos(a)
            hit = dist_cm < self.max_range
            end = min(dist_cm, self.max_range)
            steps = int(end / (self.cell * 0.7))
            for k in range(steps):
                r = k * self.cell * 0.7
                i, j = self._cell(self.x + r * s, self.y + r * c)
                if self._inside(i, j):
                    self.grid[j, i] *= 0.8                      # seen free
            if hit:                                             # HC-SR04 cone ~ +-12 deg: mark an arc
                half = math.radians(self.cone_deg)
                n = max(1, int(end * math.tan(half) / (self.cell * 0.6)))
                for k in range(-n, n + 1):
                    b = a + half * k / n
                    for dd in np.arange(0.0, self.depth_cm + 0.1, self.cell * 0.7):
                        i, j = self._cell(self.x + (end + dd) * math.sin(b), self.y + (end + dd) * math.cos(b))
                        if self._inside(i, j):
                            self.grid[j, i] = min(1.0, self.grid[j, i] + 0.6)

    def mark(self, x, y, value=1.0):
        i, j = self._cell(x, y)
        with self.lock:
            if self._inside(i, j):
                self.grid[j, i] = value

    def obstacles(self, thresh=0.5):
        with self.lock:
            js, is_ = np.nonzero(self.grid >= thresh)
        return [self._world(i, j) for i, j in zip(is_, js)]

    # ------------------------------------------------------------------ A*
    def _cost_map(self, clear=(), free_cells=()):
        occ = self.grid >= 0.5
        for (cx, cy, r) in clear:                                # e.g. the target itself is not an obstacle
            ci, cj = self._cell(cx, cy)
            rr = int(math.ceil(r / self.cell))
            occ[max(0, cj - rr):cj + rr + 1, max(0, ci - rr):ci + rr + 1] = False
        k = int(math.ceil(self.inflate_cm / self.cell))
        blocked = occ.copy()
        if k > 0 and occ.any():
            js, is_ = np.nonzero(occ)
            for dj in range(-k, k + 1):
                for di in range(-k, k + 1):
                    if di * di + dj * dj <= k * k:
                        jj, ii = np.clip(js + dj, 0, self.size - 1), np.clip(is_ + di, 0, self.size - 1)
                        blocked[jj, ii] = True
        for (fx, fy) in free_cells:                              # the robot's own cell must be a valid start
            i, j = self._cell(fx, fy)
            if self._inside(i, j):
                blocked[j, i] = False
        self._hard = occ                                         # cells actually seen occupied
        return blocked

    def plan(self, goal_x, goal_y, clear_goal_cm=10.0):
        """A* from the current pose to (goal_x, goal_y). Returns a list of world waypoints (simplified) or None."""
        with self.lock:
            start = self._cell(self.x, self.y)
            goal = self._cell(goal_x, goal_y)
            blocked = self._cost_map(clear=[(goal_x, goal_y, clear_goal_cm)], free_cells=[(self.x, self.y)])
        if not (self._inside(*start) and self._inside(*goal)):
            return None
        # The robot stops ~10 cm from an obstacle, i.e. INSIDE its own safety margin. Near the start the margin is
        # therefore soft (crossable at a high cost, to get out); everywhere else it is a wall. Occupied cells are
        # never crossed, and diagonal steps may not cut between two occupied cells.
        soft_cost = 25.0
        er = int(math.ceil((self.inflate_cm + self.cell) / self.cell))
        escape = np.zeros_like(blocked)
        for c in (start, goal):                     # the goal may also sit inside an obstacle's margin
            escape[max(0, c[1] - er):c[1] + er + 1, max(0, c[0] - er):c[0] + er + 1] = True
        hard = self._hard | (blocked & ~escape)
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        h = lambda p: math.hypot(p[0] - goal[0], p[1] - goal[1])
        openq = [(h(start), 0.0, start)]
        came, g = {start: None}, {start: 0.0}
        found = False
        while openq:
            _, gc, cur = heapq.heappop(openq)
            if cur == goal:
                found = True
                break
            if gc > g.get(cur, 1e18):
                continue
            for di, dj, w in moves:
                nb = (cur[0] + di, cur[1] + dj)
                if not self._inside(*nb) or hard[nb[1], nb[0]]:
                    continue
                if di and dj and (hard[cur[1], nb[0]] or hard[nb[1], cur[0]]):
                    continue                                       # no corner cutting
                ng = gc + w + (soft_cost if blocked[nb[1], nb[0]] else 0.0)
                if ng < g.get(nb, 1e18):
                    g[nb], came[nb] = ng, cur
                    heapq.heappush(openq, (ng + h(nb), ng, nb))
            if len(g) > 40000:
                break
        if not found:
            self.path = []
            return None
        cells = []
        p = goal
        while p is not None:
            cells.append(p)
            p = came[p]
        cells.reverse()
        pts = self._simplify(cells, blocked)
        self.path = [tuple(round(v, 1) for v in self._world(*c)) for c in pts]
        return list(self.path[1:]) or [(goal_x, goal_y)]

    def _line_free(self, a, b, blocked):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
        for t in np.linspace(0, 1, n + 1)[1:]:                  # the start cell may sit in an inflated zone
            i, j = int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t))
            if blocked[j, i]:
                return False
        return True

    def _simplify(self, cells, blocked):
        """Keep only the corners: drive straight wherever the straight line is free (escape steps through the
        soft margin are kept cell by cell)."""
        out = [cells[0]]
        k = 0
        while k < len(cells) - 1:
            if blocked[cells[k][1], cells[k][0]] and k > 0:
                out.append(cells[k + 1])
                k += 1
                continue
            nxt = len(cells) - 1
            while nxt > k + 1 and not self._line_free(cells[k], cells[nxt], blocked):
                nxt -= 1
            out.append(cells[nxt])
            k = nxt
        return out

    def path_blocked(self, goal_x, goal_y, clear_goal_cm=10.0):
        """True when the straight line from the robot to the goal crosses an (inflated) obstacle."""
        with self.lock:
            blocked = self._cost_map(clear=[(goal_x, goal_y, clear_goal_cm)], free_cells=[(self.x, self.y)])
            a, b = self._cell(self.x, self.y), self._cell(goal_x, goal_y)
        if not (self._inside(*a) and self._inside(*b)):
            return False
        return not self._line_free(a, b, blocked)

    @staticmethod
    def steer(pose, wx, wy):
        """(turn_deg, distance_cm) from pose to a waypoint. Positive turn = right."""
        x, y, h = pose
        bearing = math.degrees(math.atan2(wx - x, wy - y))
        turn = (bearing - h + 180.0) % 360.0 - 180.0
        return turn, math.hypot(wx - x, wy - y)

    def snapshot(self):
        x, y, h = self.pose()
        return {"pose": {"x": round(x, 1), "y": round(y, 1), "heading": round(h, 1)},
                "obstacles": [[round(a, 0), round(b, 0)] for a, b in self.obstacles()][:600],
                "path": [list(p) for p in self.path], "trail": [list(p) for p in self.trail[-150:]],
                "cell_cm": self.cell}
