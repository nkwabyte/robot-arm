"""Object registry: everything the robot has seen, with a persistent track ID, its number, a floor position and
its mission status. Kept in memory for the dashboard and saved to SQLite (table `objects`) so it survives restarts.

Fields (per the FEF-AI4SD spec): track_id, number (read from the handwritten label), world_x / world_y (cm, robot
start pose = origin, +y = initial forward direction), target (is it a mission target), confidence, last_seen,
status (seen | target | picked | delivered | verified | failed).

World position comes from dead reckoning (Navigator.pose) + camera bearing + range estimate - ArUco floor
markers are not used, so positions drift slowly; they are refreshed every time the object is seen again.
"""
import json
import math
import sqlite3
import threading
import time

from .settings import ROOT

SCHEMA = """
CREATE TABLE IF NOT EXISTS objects(
    run_id INTEGER, key TEXT, kind TEXT, track_id INTEGER, number INTEGER, world_x REAL, world_y REAL,
    target INTEGER, confidence REAL, last_seen REAL, status TEXT, PRIMARY KEY(run_id, key));
"""
STATUS_ORDER = ("seen", "target", "picked", "delivered", "verified", "failed")


def _load_workbench_edges(platform_y=80.0):
    p = ROOT / "data" / "workbench_map.json"
    if not p.exists():
        return {}, 20.0
    try:
        wb = json.loads(p.read_text(encoding="utf-8"))
        cyl_r = float((wb.get("cylinder") or {}).get("radius_cm", 22.09))
        rad_r = max(12.0, cyl_r - 2.0)
        edges = {
            int(n["id"]): (round(float(n["x_cm"]), 1), round(platform_y - float(n["y_cm"]), 1))
            for n in (wb.get("nodes") or [])
            if n.get("x_cm") is not None and n.get("y_cm") is not None
        }
        return edges, rad_r
    except Exception:
        return {}, 20.0


class ObjectRegistry:
    def __init__(self, memory, stale_unread_s=6.0, include_slots=True, snap_to_workbench=None):
        self.mem = memory                       # shares the robot's SQLite connection and lock
        with self.mem.lock:
            self.mem.db.executescript(SCHEMA)
        self.objects = {}                       # key -> dict
        self.lock = threading.Lock()
        self.stale_unread_s = stale_unread_s
        self.include_slots = bool(include_slots)
        self.snap_to_workbench = bool(include_slots) if snap_to_workbench is None else bool(snap_to_workbench)
        self._last_save = 0.0
        self.targets = None                     # set of numbers or None (= any)
        self.platform_y = 80.0
        if self.snap_to_workbench:
            self.workbench_edges, self.radiator_r = _load_workbench_edges(self.platform_y)
        else:
            self.workbench_edges, self.radiator_r = {}, 0.0

    # ------------------------------------------------------------------ updates
    @staticmethod
    def _key(kind, number, track_id):
        return f"{kind}:{number}" if number is not None else f"{kind}:t{track_id}"

    def observe(self, obs, pose):
        """Add / refresh every detection in a vision observation. pose = (x, y, heading_deg)."""
        now = obs.get("timestamp", time.time())
        x0, y0, h0 = pose
        streams = [("bottle", obs.get("bottles", []))]
        if self.include_slots:
            streams.append(("slot", obs.get("markers", [])))
        with self.lock:
            for kind, items in streams:
                for d in items:
                    n = d.get("stable_number")
                    tid = d.get("id")
                    if tid is None:
                        continue
                    key = self._key(kind, n, tid)
                    if n is not None:                   # the number is now known: drop the anonymous row
                        self.objects.pop(self._key(kind, None, tid), None)
                    rng, brg = d.get("range_cm_est"), d.get("bearing_deg")
                    o = self.objects.get(key) or {"kind": kind, "number": n, "status": "seen", "first_seen": now}
                    if self.snap_to_workbench and kind == "slot" and n is not None and int(n) in self.workbench_edges:
                        o["world_x"], o["world_y"] = self.workbench_edges[int(n)]
                    elif rng is not None and brg is not None:
                        a = math.radians(h0 + brg)
                        wx, wy = x0 + rng * math.sin(a), y0 + rng * math.cos(a)
                        if "world_x" in o and o["status"] not in ("picked",):
                            wx, wy = 0.6 * o["world_x"] + 0.4 * wx, 0.6 * o["world_y"] + 0.4 * wy   # smooth
                        if self.snap_to_workbench and kind == "bottle" and o["status"] != "picked" and wy <= self.platform_y + 1.0:
                            rad = math.hypot(wx, wy - self.platform_y)
                            if rad < self.radiator_r:
                                scale = (self.radiator_r + 1.5) / max(rad, 1e-3)
                                wx, wy = wx * scale, self.platform_y + (wy - self.platform_y) * scale
                        if o["status"] != "picked":
                            o["world_x"], o["world_y"] = round(wx, 1), round(wy, 1)
                    o.update(track_id=tid, number=n, last_seen=now,
                             confidence=round(float(d.get("number_conf") or d.get("score") or 0.0), 2),
                             target=bool(kind == "bottle" and n is not None and (self.targets is None or n in self.targets)))
                    self.objects[key] = o
            for k in [k for k, o in self.objects.items() if o["number"] is None and now - o["last_seen"] > self.stale_unread_s]:
                del self.objects[k]
        if now - self._last_save > 1.0:
            self.save()

    def set_status(self, kind, number, status, pos=None):
        if kind == "slot" and not self.include_slots:
            return
        with self.lock:
            key = self._key(kind, number, None)
            o = self.objects.setdefault(key, {"kind": kind, "number": number, "track_id": None, "confidence": 0.0,
                                              "last_seen": time.time(), "target": kind == "bottle"})
            o["status"] = status
            if pos is not None:
                o["world_x"], o["world_y"] = round(pos[0], 1), round(pos[1], 1)
            elif self.snap_to_workbench and number is not None and int(number) in self.workbench_edges and (kind == "slot" or status in ("delivered", "verified")):
                o["world_x"], o["world_y"] = self.workbench_edges[int(number)]
        self.save()

    def reset(self, targets=None):
        with self.lock:
            self.objects.clear()
            self.targets = set(targets) if targets else None

    # ------------------------------------------------------------------ queries
    def get(self, kind, number):
        with self.lock:
            o = self.objects.get(self._key(kind, number, None))
            return dict(o) if o else None

    def table(self):
        now = time.time()
        with self.lock:
            rows = [dict(o, age_s=round(now - o["last_seen"], 1)) for o in self.objects.values()]
        rows.sort(key=lambda o: (o["kind"] != "bottle", o["number"] is None, o["number"] or 0))
        return rows

    def save(self):
        self._last_save = time.time()
        run = self.mem.run_id or 0
        with self.lock:
            rows = [(run, k, o["kind"], o.get("track_id"), o["number"], o.get("world_x"), o.get("world_y"),
                     int(bool(o.get("target"))), o.get("confidence"), o.get("last_seen"), o.get("status"))
                    for k, o in self.objects.items() if o["number"] is not None]
        if not rows:
            return
        with self.mem.lock:
            self.mem.db.executemany("INSERT OR REPLACE INTO objects VALUES(?,?,?,?,?,?,?,?,?,?,?)", rows)
            self.mem.db.commit()

    def history(self, run_id):
        with self.mem.lock:
            rows = self.mem.db.execute("SELECT kind, number, world_x, world_y, status FROM objects WHERE run_id=?",
                                       (run_id,)).fetchall()
        return [dict(zip(("kind", "number", "world_x", "world_y", "status"), r)) for r in rows]
