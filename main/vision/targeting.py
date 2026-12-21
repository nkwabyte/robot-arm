"""Click-to-target: the operator clicks an object in the dashboard's camera view, then clicks where it should go.

  1. SELECT OBJECT, click it in the camera picture
       - on a detected bottle label -> that ByteTrack track (its number, if read, is a fallback if the ID is lost)
       - anywhere else              -> a generic object: a box is cut around the click (GrabCut) and followed by
                                       OpenCV's CSRT tracker (any object, no label needed)
  2. SELECT PLACE, click the destination
       - on a slot card             -> that slot (track ID + number)
       - on the floor               -> that floor point, converted to world coordinates with the floor calibration
                                       from tools/calibrate_ik.py (camera fixed on the body) and the robot's pose
       - nothing selected           -> the robot puts the object down in front of itself
  3. GO -> Mission.start_click(): TRACK -> APPROACH -> ALIGN -> PICK -> TRANSPORT -> DROP -> COMPLETE

Every movement still goes through the SafetyGuard; this module only says WHERE the target is.
Floor clicks need the camera calibration: without it only slots can be chosen as the destination.
"""
import math
import threading
import time

import cv2
import numpy as np

from ..core.settings import resolve
from ..hardware.ik import PixelToWorld, ik_config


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
        self.p2w = None
        self.calibration = "none"
        k = ik_config(cfg)
        try:
            self.p2w, info = PixelToWorld.load(resolve(cfg, k["calibration_file"]))
            self.calibration = f"{len(info['pixels'])} points, max error {info['max_error_cm']} cm"
        except Exception:
            pass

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
        x0, y0, h = self.nav.pose()
        a = math.radians(h)
        return x0 + rx * math.cos(a) + ry * math.sin(a), y0 - rx * math.sin(a) + ry * math.cos(a)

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
        if stage == "pick":
            return self._select_pick(px, py, obs, frame)
        if stage == "place":
            return self._select_place(px, py, obs)
        return {"ok": False, "reason": "stage must be pick or place"}

    def _select_pick(self, px, py, obs, frame):
        hits = [b for b in obs.get("bottles", []) if b.get("id") is not None and b.get("box") and (
            _contains(b["box"], px, py) or _contains(b.get("label_box"), px, py))]
        if hits:
            b = min(hits, key=lambda d: (d["box"][2] - d["box"][0]) * (d["box"][3] - d["box"][1]))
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
        self._remember(t)                            # known direction from the moment of the click
        with self.lock:
            self.pick = t
        return {"ok": True, "reason": f"target: {what}"}

    def _select_place(self, px, py, obs):
        hits = [m for m in obs.get("markers", []) if m.get("id") is not None and m.get("box") and _contains(m["box"], px, py)]
        if hits:
            m = hits[0]
            p = {"kind": "slot", "track_id": m["id"], "number": m.get("stable_number"), "box": list(m["box"]), "lost": 0,
                 "bearing": m.get("bearing_deg", 0.0), "range": m.get("range_cm_est")}
            self._remember(p)
            what = f"slot {m.get('stable_number') or '?'} (track #{m['id']})"
        else:
            f = self._floor(px, py)
            if f is None:
                return {"ok": False, "reason": "floor clicks need the camera calibration (tools/calibrate_ik.py); "
                                               "click on a slot card instead" if self.p2w is None else
                        "that point is not on the floor in front of the robot"}
            wx, wy = self._to_world(*f)
            p = {"kind": "floor", "world": (round(wx, 1), round(wy, 1)), "pixel": (px, py)}
            what = f"floor point {f[0]:+.0f} cm right, {f[1]:.0f} cm ahead"
        with self.lock:
            self.place = p
        return {"ok": True, "reason": f"place: {what}"}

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
    def update(self, obs, frame):
        """Called for every processed frame: follow the targets, attach `obs['click']` for the mission."""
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
                    if det is not None:
                        pk["number"] = pk.get("number") or det.get("stable_number")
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
            return self._snap_locked(*(self._last_size if hasattr(self, "_last_size") else (None, None)))
