"""Click-to-target: the operator clicks an object in the dashboard's camera view, then clicks where it should go.

  1. SELECT OBJECT, click it in the camera picture
       - on a detected bottle label -> that ByteTrack track (its number, if read, is a fallback if the ID is lost)
       - anywhere else              -> a generic object: a box is cut around the click (GrabCut) and followed by
                                       OpenCV's CSRT tracker (any object, no label needed)
  2. SELECT PLACE, click the destination
       - on the raised plate        -> the nearest spot of the plate's FRONT ROW (green dots, row 7): the short
                                       arm (D43) reaches only that row (plate_row.py)
       - nothing selected           -> the robot puts the object down in front of itself
  3. GO -> Mission.start_click(): TRACK -> APPROACH -> ALIGN -> PICK -> TRANSPORT -> DROP -> COMPLETE

Simple and robust (2026-12-21): with the floor calibration, both clicks become fixed points in the odometry frame
the moment they are made (the object's floor position; the spot on the plate). The robot drives to those points by
dead reckoning. The camera only refines a point when it sees the object (or spot) near where it should be, so a few
frames without it (a turn, motion blur, the object below the camera's view) no longer end the task with "lost sight
of the target". Without the calibration the old bearing tracking is used and only the object can be chosen.

Every movement still goes through the SafetyGuard; this module only says WHERE the target is.
"""
import math
import threading
import time
from typing import Any

import cv2
import numpy as np

from ..core.settings import resolve
from ..hardware.ik import PixelToWorld, ik_config
from .plate_row import PlateRow, arm_to_odom, edge_row_point, odom_to_arm, plate_edge


def _make_tracker():
    for name in ("TrackerCSRT_create", "TrackerKCF_create", "TrackerMIL_create"):
        for mod in (cv2, getattr(cv2, "legacy", None)):
            if mod is not None and hasattr(mod, name):
                return getattr(mod, name)(), name.replace("_create", "")
    return None, None


def _contains(box, x, y, margin=12):
    if not box or len(box) < 4:
        return False
    return box[0] - margin <= x <= box[2] + margin and box[1] - margin <= y <= box[3] + margin


def grabcut_box(frame, x, y, half=60, default=50):
    """Box around the object under the click: GrabCut in a window around it, keep the component under the click."""
    H, W = frame.shape[:2]
    x0, y0, x1, y1 = max(0, x - half), max(0, y - half), min(W, x + half), min(H, y + half)
    try:
        mask = np.zeros(frame.shape[:2], np.uint8)
        rect = (x0 + 4, y0 + 4, max(8, x1 - x0 - 8), max(8, y1 - y0 - 8))
        bg, fg = np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64)
        cv2.grabCut(frame, mask, rect, bg, fg, 3, cv2.GC_INIT_WITH_RECT)
        m = np.where((mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
        k = lab[min(H - 1, y), min(W - 1, x)]
        if k == 0:                                  # click landed on background: nearest component
            if n <= 1:
                raise ValueError("nothing segmented")
            k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        bx, by, bw, bh, area = stats[k]
        if area < 40 or bw < 8 or bh < 8:
            raise ValueError("too small")
        return [int(bx), int(by), int(bx + bw), int(by + bh)]
    except Exception:
        d = default // 2
        return [max(0, x - d), max(0, y - d), min(W, x + d), min(H, y + d)]


class ClickTargeting:
    def __init__(self, cfg, nav, f_px_fn):
        self.cfg = cfg
        self.nav = nav
        self.f_px_fn = f_px_fn                # (frame_w) -> focal length in pixels
        self.lock = threading.Lock()
        self.pick = None
        self.place = None
        self._last_size = None
        self.p2w = None
        self.calibration = "none"
        k = ik_config(cfg)
        try:
            self.p2w, info = PixelToWorld.load(resolve(cfg, k["calibration_file"]))
            self.calibration = f"{len(info['pixels'])} points, max error {info['max_error_cm']} cm"
        except Exception:
            pass
        self.base_ahead = float(((cfg.get("safety") or {}).get("vial_keepout") or {}).get("base_axis_ahead_cm", 6.2))
        self.box_low = float(((cfg.get("safety") or {}).get("vial_keepout") or {}).get("box_bottom_frac", 0.0))
        self.frame_h = int(((cfg.get("cameras") or {}).get("front") or cfg.get("camera") or {}).get("height", 480))
        self.radius = float((cfg.get("mission") or {}).get("vial_radius_cm", 1.4))
        self.refine_cm = float((cfg.get("mission") or {}).get("click_refine_cm", 6.0))
        self.plate = PlateRow(cfg, self.p2w)
        self.desk: Any = None                 # DeskRoute: the front-row spots as known points (set by the app)
        self.keepout: Any = None              # VialKeepOut: which vials stand where (set by the app)

    # ------------------------------------------------------------------ geometry
    def _bearing(self, cx, W):
        return math.degrees(math.atan2(cx - W / 2, self.f_px_fn(W)))

    def _floor(self, px, py):
        """Pixel -> (x right, y forward) cm in the robot frame, or None without calibration."""
        if self.p2w is None:
            return None
        x, y = self.p2w.map(px, py)
        return (x, y) if y > 0 else None

    def _to_world(self, rx, ry):
        """Arm-frame point -> odometry (the frame the Navigator and the vial keep-out use)."""
        return arm_to_odom(self.nav.pose(), (rx, ry), self.base_ahead)

    def to_arm(self, world):
        """Odometry point -> arm-frame (x, y) cm from the current pose."""
        return odom_to_arm(self.nav.pose(), world, self.base_ahead)

    def _box_world(self, box, vial=True):
        """Odometry position of the axis of a vial / object standing on the desk in detection box `box`: the box's
        bottom-centre is its nearest point on the desk, the axis one radius farther. None without calibration. `vial`: a detector box, which ends a
        little above the base - corrected as in the vial map (keepout.locate), so that both put a vial at one place."""
        v = float(box[3]) if box else 0.0
        if box and vial and v < self.frame_h - 3:
            v += self.box_low * (v - float(box[1]))
        f = self._floor((box[0] + box[2]) / 2.0, v) if box else None
        if f is None:
            return None
        d = math.hypot(*f)
        x, y = f[0] * (d + self.radius) / d, f[1] * (d + self.radius) / d
        return self._to_world(x, y)

    # ------------------------------------------------------------------ selection
    def clear(self, what="all"):
        with self.lock:
            if what in ("all", "pick"):
                self.pick = None
            if what in ("all", "place"):
                self.place = None
        return {"ok": True, "reason": f"cleared {what}"}

    def select(self, stage, px, py, obs, frame):
        if obs is None or frame is None:
            return {"ok": False, "reason": "no camera picture yet"}
        H, W = frame.shape[:2]
        px, py = int(round(px)), int(round(py))
        if not (0 <= px < W and 0 <= py < H):
            return {"ok": False, "reason": "click is outside the picture"}
        if stage == "auto":
            # the dashboard's one-click flow: a vial -> the object; the plate -> the place; nothing else
            # Once the object is chosen, a click on the plate is the destination even where the cap of a vial standing
            # in front of the plate overlaps it (such a click used to change the object instead, unnoticed)
            self._frame = frame
            if self.desk is not None and self.pick is not None and self._on_plate(px, py, frame):
                return self._select_place(px, py, obs)
            if self._vial_at(px, py, obs) is not None:
                return self._select_pick(px, py, obs, frame)
            if self._on_plate(px, py, frame):
                return self._select_place(px, py, obs)
            return {"ok": False, "reason": "click a vial to pick it up, or the plate's front row to put it there"}
        if stage == "pick":
            return self._select_pick(px, py, obs, frame)
        if stage == "place":
            self._frame = frame
            return self._select_place(px, py, obs)
        return {"ok": False, "reason": "stage must be pick or place"}

    def _vial_at(self, px, py, obs):
        """The detected vial under the click (the smallest box if they overlap), or None."""
        hits = [b for b in obs.get("bottles", []) if b.get("id") is not None and b.get("box") and (
            _contains(b["box"], px, py) or _contains(b.get("label_box"), px, py))]
        return min(hits, key=lambda d: (d["box"][2] - d["box"][0]) * (d["box"][3] - d["box"][1])) if hits else None

    def _on_plate(self, px, py, frame):
        """Is the click on the raised plate (beyond its front edge)? Uses the front-row dots when they are in view,
        else the plate's outline."""
        if self.p2w is None:
            return False
        self.plate.p2w = self.p2w
        c = self.plate.to_plate(px, py)
        if c is None:
            return False
        spots = self.plate.first_row(frame)
        if spots:
            edge_y = min(sp["xy"][1] for sp in spots) - float(self.plate.c["row_in_cm"])
            return c[1] >= edge_y - 1.0
        e = plate_edge(self.plate, frame)
        if e is None:
            return False
        return (c[0] - e["p"][0]) * e["n"][0] + (c[1] - e["p"][1]) * e["n"][1] >= -1.0

    def _select_pick(self, px, py, obs, frame):
        b = self._vial_at(px, py, obs)
        if b is not None:
            t = {"kind": "bottle", "track_id": b["id"], "number": b.get("stable_number"), "box": list(b["box"]),
                 "lost": 0, "t": time.time()}
            what = f"bottle {b.get('stable_number') or '(number not read yet)'} - track #{b['id']}"
        else:
            box = grabcut_box(frame, px, py)
            tracker, name = _make_tracker()
            if tracker is None:
                return {"ok": False, "reason": "no OpenCV tracker available; click on a detected bottle"}
            tracker.init(frame, (box[0], box[1], box[2] - box[0], box[3] - box[1]))
            t = {"kind": "object", "tracker": tracker, "tracker_name": name, "number": None, "box": box,
                 "lost": 0, "t": time.time(), "template": frame[box[1]:box[3], box[0]:box[2]].copy()}
            what = f"object at ({px}, {py}), followed by {name}"
            if max(box[2] - box[0], box[3] - box[1]) < 24:
                what += " - it is small in the picture, so tracking may fail; drive closer first if it does"
        b = t["box"]
        t["bearing"] = round(self._bearing((b[0] + b[2]) / 2, frame.shape[1]), 2)
        w = self._box_world(b, t["kind"] == "bottle")
        if w is not None:
            t["world"] = (round(w[0], 1), round(w[1], 1))     # a fixed point from now on (see the module doc)
        self._remember(t)                            # known direction from the moment of the click
        with self.lock:
            self.pick = t
        return {"ok": True, "reason": f"target: {what}"}

    def _vials(self):
        """Desk vials that stay where they are: not the one selected for picking."""
        if self.keepout is None:
            return []
        w = self.pick.get("world") if self.pick else None
        return [v for v in self.keepout.confirmed() if w is None or math.hypot(v[0] - w[0], v[1] - w[1]) > 5.0]

    def select_vial_near(self, world, obs):
        """Select the detected vial standing at odometry point `world` for picking (the automatic mission chooses it
        from the vial map). Its place is fixed from now on, as for a clicked vial. -> True if it is in view."""
        b = self._near_world({"world": world}, (obs or {}).get("bottles", []))
        if b is None or not self._last_size:
            return False
        w = self._box_world(b["box"])
        t = {"kind": "bottle", "track_id": b["id"], "number": b.get("stable_number"), "box": list(b["box"]), "lost": 0,
             "t": time.time(), "bearing": round(self._bearing((b["box"][0] + b["box"][2]) / 2, self._last_size[0]), 2),
             "world": (round(w[0], 1), round(w[1], 1))}
        self._remember(t)
        with self.lock:
            self.pick = t
        return True

    def select_node(self, node):
        """The destination is a node of the workbench map. The arm reaches only the plate's front row (700-714); a
        spot the robot cannot stand in front of is moved to the nearest one it can."""
        if self.desk is None or self.p2w is None:
            return {"ok": False, "reason": "choosing a place on the map needs the camera calibration and the desk setup "
                                           "(mission.desk)"}
        if node not in self.desk.spots:
            return {"ok": False, "reason": f"node {node} is out of the arm's reach: choose a spot of the plate's front "
                                           "row (nodes 700-714)"}
        return self._place_node(self.desk.spots[node][0])

    def _place_node(self, x, **extra):
        node, asked, why = self.desk.resolve(x, self._vials())
        if node is None:
            return {"ok": False, "reason": f"spot {asked}: {why}, and no other front-row spot can be reached"}
        with self.lock:
            self.place = {"kind": "row_spot", "world": self.desk.spots[node], "node": node, "estimated": True, **extra}
        r = f"place: front-row spot {node}"
        if node != asked:
            # (vials standing behind others are not seen yet: the spot is checked again on the way)
            r += (f" - the robot cannot get to spot {asked} ({why}), this is the nearest one it can reach as far as the "
                  "camera sees now; it may change on the way")
        return {"ok": True, "reason": r, "node": node}

    def _select_place(self, px, py, obs):
        """The destination is a spot of the plate's first row: the one nearest the click."""
        if self.p2w is None:
            return {"ok": False, "reason": "choosing a place needs the camera calibration (tools/calibrate_ik.py)"}
        frame = getattr(self, "_frame", None)
        self.plate.p2w = self.p2w                           # the calibration may be (re)loaded after start-up
        spots = self.plate.first_row(frame, list(obs.get("bottles", [])) + list(obs.get("ood", [])))
        c = self.plate.to_plate(px, py)
        if not spots:
            # too far to make out the dots (beyond ~55 cm): aim at the front row from the plate's edge; the robot
            # places only once it sees a free dot there (mission.py)
            e = plate_edge(self.plate, frame)
            if e is None:
                return {"ok": False, "reason": "the raised plate is not in view: turn toward it and click on it"}
            near = c if c is not None else e["p"]
            # vial caps in front of the plate break up its outline, so the seen part is often shorter than the plate
            # (Webots: a click 22 cm beyond the last seen piece was refused). The spot is confirmed from the dots
            # when the robot is close, so allow some slack here.
            slack = 5.0 if e["dist"] < 60.0 else 25.0
            if not (e["x_range"][0] - slack <= near[0] <= e["x_range"][1] + slack):
                return {"ok": False, "reason": "click on the plate itself (its front row)"}
            x, y = edge_row_point(e, near, float(self.plate.c["row_in_cm"]))
            wx, wy = self._to_world(x, y)
            if self.desk is not None:
                return self._place_node(wx, pixel=(round(px, 1), round(py, 1)))
            with self.lock:
                self.place = {"kind": "row_spot", "world": (round(wx, 1), round(wy, 1)), "estimated": True,
                              "pixel": (round(px, 1), round(py, 1)), "xy_at_click": (round(x, 1), round(y, 1))}
            return {"ok": True, "reason": f"place: the plate's front row about {y:.0f} cm ahead (the exact spot is "
                                          "picked when the robot is close enough to see the dots)"}
        best = min(spots, key=lambda sp: math.hypot(sp["xy"][0] - c[0], sp["xy"][1] - c[1]) if c else
                   math.hypot(sp["px"][0] - px, sp["px"][1] - py))
        if not best["free"]:
            return {"ok": False, "reason": "that front-row spot already has a vial on it: click a free one"}
        wx, wy = self._to_world(*best["xy"])
        p = {"kind": "row_spot", "world": (round(wx, 1), round(wy, 1)), "pixel": best["px"],
             "xy_at_click": best["xy"]}
        if self.desk is not None:
            node, asked, _ = self.desk.resolve(wx, self._vials())
            if node != asked:
                return self._place_node(wx, pixel=best["px"])
            p["node"] = node
        with self.lock:
            self.place = p
        return {"ok": True, "reason": f"place: front-row spot {best['xy'][0]:+.0f} cm right, "
                                      f"{best['xy'][1]:.0f} cm ahead"}

    def _remember(self, t):
        """Store where the target is in WORLD bearing, so it can be found again after the robot turns."""
        if "bearing" in t:
            t["world_bearing"] = (self.nav.pose()[2] + t["bearing"]) % 360.0

    def _predicted(self, t):
        if "world_bearing" not in t:
            return None
        return (t["world_bearing"] - self.nav.pose()[2] + 180.0) % 360.0 - 180.0

    def _reacquire(self, t, dets, W, tol=6.0):
        """Same object, new track ID: the detection closest to where the target should now appear, and of a
        similar size (so a different object that happens to be in that direction is not taken)."""
        pred = self._predicted(t)
        if pred is None:
            return None
        ob = t.get("box")
        osz = max(ob[2] - ob[0], ob[3] - ob[1]) if ob else None
        best = None
        for d in dets:
            if d.get("id") is None:
                continue
            b = d["box"]
            if osz and not 0.6 <= max(b[2] - b[0], b[3] - b[1]) / max(osz, 1) <= 1.7:
                continue
            err = abs(self._bearing((b[0] + b[2]) / 2, W) - pred)
            if err < tol and (best is None or err < best[0]):
                best = (err, d)
        return best[1] if best else None

    # ------------------------------------------------------------------ per frame
    def update(self, obs, frame, settled=True):
        """Called for every processed frame: follow the targets, attach `obs['click']` for the mission. Fixed
        desk points are refined only from `settled` frames (robot and arm still, so the pose fits the frame)."""
        if frame is None:
            return
        H, W = frame.shape[:2]
        self._last_size = (W, H)
        with self.lock:
            pk, pl = self.pick, self.place
            if pk is not None:
                det = None
                if pk["kind"] == "bottle":
                    bs = obs.get("bottles", [])
                    det = None
                    if pk.get("number") is not None:          # a read number is the safest key
                        det = next((b for b in bs if b.get("stable_number") == pk["number"]), None)
                    if det is None:
                        det = next((b for b in bs if b.get("id") == pk["track_id"] and (
                            pk.get("number") is None or b.get("stable_number") in (None, pk["number"]))), None)
                    if det is None:
                        det = self._reacquire(pk, [b for b in bs if pk.get("number") is None
                                                   or b.get("stable_number") in (None, pk["number"])], W)
                    if det is not None:
                        pk["track_id"] = det["id"]              # same bottle, possibly a new track after a turn
                    if det is None and pk.get("world") is not None:
                        det = self._near_world(pk, bs)          # same place on the desk: the same object
                        if det is not None:
                            pk["track_id"] = det["id"]
                    if det is not None:
                        if pk.get("number") is None and det.get("stable_number") is not None:
                            # with a known place, only the label of the vial standing there: the one right behind it
                            # has the same bearing, and vial 3 was reported as "bottle 7" (Webots, 2026-12-22)
                            w = self._box_world(det["box"]) if pk.get("world") is not None else None
                            if pk.get("world") is None or (settled and w is not None and math.hypot(
                                    w[0] - pk["world"][0], w[1] - pk["world"][1]) <= self.refine_cm):
                                pk["number"] = det["stable_number"]
                        pk["box"] = list(det["box"])
                        pk["range"] = det.get("range_cm_est")
                else:
                    ok, r = pk["tracker"].update(frame)
                    if ok and r[2] > 2 and r[3] > 2:
                        det = True
                        pk["box"] = [int(r[0]), int(r[1]), int(r[0] + r[2]), int(r[1] + r[3])]
                        pk["range"] = None
                    else:
                        det = self._rematch(pk, frame)
                if det is None:
                    pk["lost"] += 1
                else:
                    pk["lost"] = 0
                    b = pk["box"]
                    pk["bearing"] = round(self._bearing((b[0] + b[2]) / 2, W), 2)
                    f = self._floor((b[0] + b[2]) / 2, b[3])          # bottom centre touches the floor
                    if f is not None:
                        pk["range"] = round(math.hypot(*f), 1)
                        pk["bearing"] = round(math.degrees(math.atan2(f[0], f[1])), 2)
                    self._remember(pk)
                    if pk.get("world") is not None and settled and pk["box"][3] < H - 3:
                        # (a box cut off at the bottom of the picture puts the vial too near)
                        w = self._box_world(pk["box"], pk["kind"] == "bottle")
                        # refine only from a sighting near the remembered point (a far one is another object)
                        if w is not None and math.hypot(w[0] - pk["world"][0], w[1] - pk["world"][1]) <= self.refine_cm:
                            pk["world"] = (round(w[0], 1), round(w[1], 1))
            if pl is not None and pl["kind"] == "slot":
                ms = obs.get("markers", [])
                m = None
                if pl.get("number") is not None:              # slot IDs can jump to the next card: number first
                    m = next((x for x in ms if x.get("stable_number") == pl["number"]), None)
                if m is None:                                 # an ID match must not contradict a read number
                    m = next((x for x in ms if x.get("id") == pl["track_id"] and (
                        pl.get("number") is None or x.get("stable_number") in (None, pl["number"]))), None)
                if m is None:
                    m = self._reacquire(pl, [x for x in ms if pl.get("number") is None
                                             or x.get("stable_number") in (None, pl["number"])], W, tol=4.0)
                if m is not None:
                    pl["track_id"] = m["id"]
                if m is None:
                    pl["lost"] += 1
                else:
                    pl.update(lost=0, box=list(m["box"]), number=pl.get("number") or m.get("stable_number"),
                              bearing=m.get("bearing_deg"), range=m.get("range_cm_est"))
                    self._remember(pl)
            obs["click"] = self._snap_locked(W, H)

    def _near_world(self, t, dets):
        """The detection standing within refine_cm of the target's remembered desk position, if any."""
        best = None
        for d in dets:
            if d.get("id") is None or not d.get("box"):
                continue
            w = self._box_world(d["box"])
            if w is None:
                continue
            e = math.hypot(w[0] - t["world"][0], w[1] - t["world"][1])
            if e <= self.refine_cm and (best is None or e < best[0]):
                best = (e, d)
        return best[1] if best else None

    def _rematch(self, t, frame):
        """Generic object lost by the tracker (e.g. after a turn): template search near the predicted position."""
        tpl = t.get("template")
        if tpl is None or tpl.size == 0:
            return None
        H, W = frame.shape[:2]
        pred = self._predicted(t)
        th, tw = tpl.shape[:2]
        if pred is None or th >= H or tw >= W:
            return None
        cx = W / 2 + self.f_px_fn(W) * math.tan(math.radians(pred))
        x0, x1 = int(max(0, cx - 2.5 * tw)), int(min(W, cx + 2.5 * tw))
        if x1 - x0 <= tw:
            return None
        res = cv2.matchTemplate(frame[:, x0:x1], tpl, cv2.TM_CCOEFF_NORMED)
        _, score, _, loc = cv2.minMaxLoc(res)
        if score < 0.55:
            return None
        bx, by = x0 + loc[0], loc[1]
        t["box"] = [bx, by, bx + tw, by + th]
        tracker, _ = _make_tracker()
        tracker.init(frame, (bx, by, tw, th))
        t["tracker"] = tracker
        return True

    # ------------------------------------------------------------------ views
    def floor_target(self):
        """For a floor destination: (turn_deg, distance_cm) from the current pose."""
        with self.lock:
            if self.place is None or self.place["kind"] != "floor":
                return None
            wx, wy = self.place["world"]
        return self.nav.steer(self.nav.pose(), wx, wy)

    def _snap_locked(self, W=None, H=None):
        def clean(t):
            if t is None:
                return None
            return {k: v for k, v in t.items() if k not in ("tracker", "template")}
        return {"pick": clean(self.pick), "place": clean(self.place), "frame": [W, H] if W else None,
                "calibration": self.calibration}

    def snapshot(self):
        with self.lock:
            return self._snap_locked(*(self._last_size or (None, None)))
