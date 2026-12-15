"""Hardware-free simulation (python run.py --simulate).

A small 2-D arena with numbered bottles and a numbered platform.  The simulated camera renders frames with the
same bottle sprites used for the training data, so the REAL vision pipeline (detector, number reader, tracker),
mission and safety layers run unchanged; only the Arduino link, PCA9685 and camera are replaced.

Coordinates in cm: x to the right, y forward.  Heading psi in degrees, 0 = +y, a right turn increases psi.
"""
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from generate_dataset import BottleFactory, composite  # noqa: E402

from .pca9685 import NullPCA9685  # noqa: E402


class SimWorld:
    def __init__(self, cfg, n_bottles=5, seed=1, numbers=None, time_scale=30.0, platform_y=80.0):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.time_scale = time_scale
        self.lock = threading.RLock()
        self.W, self.H = cfg["camera"]["width"], cfg["camera"]["height"]
        self.f_px = (self.W / 2) / math.tan(math.radians(cfg["camera"]["hfov_deg"]) / 2)
        self.cam_h = 6.0
        self.bottle_h = cfg["vision"]["bottle_height_cm"]
        self.card_w, self.card_h = cfg["vision"]["marker_width_cm"], cfg["vision"]["marker_width_cm"] * 0.668
        self.x = self.y = 0.0
        self.psi = 0.0
        self.platform_y = platform_y
        self.slot_pitch = 10.0
        lo, hi = cfg["vision"]["label_min"], cfg["vision"]["label_max"]
        self.slot_numbers = list(range(lo, hi + 1))
        self.slot_x = {n: (i - (len(self.slot_numbers) - 1) / 2) * self.slot_pitch for i, n in enumerate(self.slot_numbers)}
        nums = list(numbers) if numbers else list(self.rng.choice(self.slot_numbers, size=n_bottles, replace=False))
        self.bottles = {}
        self._layout(nums)
        self.obstacles = []                 # (x, y, radius_cm) boxes/cylinders the ultrasonic sees (A* tests)
        self.collisions = 0
        self.held = None
        self.placed = {}                    # number -> slot actually used
        self.dropped_wrong = []
        self.batt_adc = 540
        self.factory = BottleFactory()
        self._sprites = {}
        self.reach_cm = float(cfg["mission"]["pick_distance_cm"])
        self.fwd_cm_s, self.turn_deg_s = cfg["drive"]["forward_cm_per_s"], cfg["drive"]["turn_deg_per_s"]

    # ------------------------------------------------------------------ layout
    def _layout(self, numbers):
        pts = []
        for n in numbers:
            for _ in range(500):
                r, a = self.rng.uniform(40, 85), self.rng.uniform(0, 2 * math.pi)
                p = (r * math.sin(a), r * math.cos(a))
                if p[1] > self.platform_y - 25:            # keep clear of the platform
                    continue
                if abs(p[0]) > 105 or p[1] < -105:
                    continue
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 22 for q in pts):
                    break
            pts.append(p)
            self.bottles[int(n)] = p

    # ------------------------------------------------------------------ geometry
    def _rel(self, ox, oy):
        dx, dy = ox - self.x, oy - self.y
        s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
        return dx * s + dy * c, dx * c - dy * s      # forward, right

    def ultrasonic(self):
        with self.lock:
            best = 400.0
            s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
            for (bx, by) in self.bottles.values():
                f, r = self._rel(bx, by)
                if f > 0 and abs(r) < 2.0 + 0.17 * f:
                    best = min(best, math.hypot(f, r) - 1.4)
            if c > 0.15:                               # platform line
                t = (self.platform_y - self.y) / c
                px = self.x + s * t
                if t > 0 and abs(px) <= max(abs(v) for v in self.slot_x.values()) + 8:
                    best = min(best, t - 2.0)
            for (ox, oy, rad) in self.obstacles:
                f, r = self._rel(ox, oy)
                if f > 0 and abs(r) < rad + 0.17 * f:
                    best = min(best, math.hypot(f, r) - rad)
            for wall in (self._wall(s, c)):
                best = min(best, wall)
            return round(max(2.0, best + float(self.rng.normal(0, 0.25))), 1) if best < 300 else None

    def _wall(self, s, c):
        out, lim = [], 130.0
        if s > 1e-3:
            out.append((lim - self.x) / s)
        if s < -1e-3:
            out.append((-lim - self.x) / s)
        if c < -1e-3:
            out.append((-lim - self.y) / c)
        return [d for d in out if d > 0]

    def apply_drive(self, left, right, ms, limit_cm, speed_ref, turn_ref):
        """Integrate motion for ms; stop early at the obstacle limit. Returns the reason the move ended."""
        with self.lock:
            lin = (left + right) / 2.0 / speed_ref * self.fwd_cm_s * float(self.rng.normal(1.0, 0.04))
            ang = (left - right) / 2.0 / turn_ref * self.turn_deg_s * float(self.rng.normal(1.0, 0.06))
            t = 0.0
            while t < ms / 1000.0 - 1e-9:
                dt = min(0.02, ms / 1000.0 - t)
                if lin > 0:
                    d = self.ultrasonic()
                    if d is not None and d < limit_cm:
                        return "obstacle"
                self.psi = (self.psi + ang * dt) % 360.0
                s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
                nx, ny = self.x + s * lin * dt, self.y + c * lin * dt
                hit = any(math.hypot(nx - ox, ny - oy) < rad + 7.0 for ox, oy, rad in self.obstacles)
                if hit:
                    self.collisions += 1
                elif abs(nx) < 125 and -125 < ny < self.platform_y - 3:
                    self.x, self.y = nx, ny
                t += dt
            return "time"

    # ------------------------------------------------------------------ arm interaction
    def grasp(self):
        with self.lock:
            if self.held is not None:
                return
            s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
            rx, ry = self.x + s * self.reach_cm, self.y + c * self.reach_cm
            hit = [(math.hypot(bx - rx, by - ry), n) for n, (bx, by) in self.bottles.items()]
            hit = [h for h in hit if h[0] < 5.5]
            if hit:
                n = min(hit)[1]
                self.held = n
                del self.bottles[n]

    def release(self):
        with self.lock:
            if self.held is None:
                return
            s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
            rx, ry = self.x + s * self.cfg["mission"]["place_distance_cm"], self.y + c * self.cfg["mission"]["place_distance_cm"]
            n = self.held
            slot_x = self.slot_x.get(n)
            if slot_x is not None and abs(rx - slot_x) < 4.5 and self.platform_y - ry < 8:
                self.placed[n] = n
            else:                                        # not at its own slot: it falls on the floor
                self.dropped_wrong.append(n)
                self.bottles[n] = (rx, min(ry, self.platform_y - 6))
            self.held = None

    # ------------------------------------------------------------------ camera
    def _sprite(self, n):
        if n not in self._sprites:
            self._sprites[n] = self.factory.sprite(n, target_h=520)[:3]
        return self._sprites[n]

    def _project(self, f, r, z):
        return self.W / 2 + self.f_px * r / f, self.H / 2 - self.f_px * (z - self.cam_h) / f

    def render(self):
        with self.lock:
            W, H = self.W, self.H
            frame = np.zeros((H, W, 3), np.float32)
            frame[: H // 2] = (0.78, 0.74, 0.70)
            frame[H // 2:] = (0.70, 0.66, 0.60)
            frame[H // 2 - 2: H // 2 + 2] = (0.55, 0.52, 0.50)
            items = []
            for n, (bx, by) in self.bottles.items():
                f, r = self._rel(bx, by)
                if f > 4.0:
                    items.append((f, "b", n, r))
            # platform board (drawn as one wide strip) and cards
            ys = self.platform_y
            s, c = math.sin(math.radians(self.psi)), math.cos(math.radians(self.psi))
            for n, sx in self.slot_x.items():
                f, r = self._rel(sx, ys)
                if f > 4.0:
                    items.append((f + 0.01, "m", n, r))
            items.sort(key=lambda t: -t[0])
            board_drawn = False
            for f, kind, n, r in items:
                if kind == "m":
                    if not board_drawn:
                        self._draw_board(frame)
                        board_drawn = True
                    self._draw_card(frame, n, f, r)
                else:
                    self._draw_bottle(frame, n, f, r)
            if not board_drawn:
                pass
            frame += self.rng.normal(0, 0.008, frame.shape).astype(np.float32)
            return (np.clip(frame, 0, 1) * 255).astype(np.uint8)

    def _draw_board(self, frame):
        xs = [min(self.slot_x.values()) - 6, max(self.slot_x.values()) + 6]
        pts = []
        for x in xs:
            f, r = self._rel(x, self.platform_y)
            f = max(f, 3.0)
            pts.append((self._project(f, r, 0.0), self._project(f, r, 9.0)))
        (a0, a1), (b0, b1) = pts
        poly = np.array([a0, a1, b1, b0], np.int32)
        cv2.fillPoly(frame, [poly], (0.36, 0.48, 0.60))   # light-wood board (BGR)

    def _hand_digit(self, n, ink, paper, size=96):
        """A handwritten-looking number (script font) on a patch - like the real labels."""
        img = np.zeros((size, size, 3), np.uint8)
        img[:] = paper
        t = str(n)
        sc = 2.4 if len(t) == 1 else 1.5
        (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SCRIPT_SIMPLEX, sc, 5)
        cv2.putText(img, t, ((size - tw) // 2, (size + th) // 2), cv2.FONT_HERSHEY_SCRIPT_SIMPLEX, sc, ink, 5, cv2.LINE_AA)
        return img

    def _draw_card(self, frame, n, f, r):
        if self.cfg["vision"].get("detector") == "handwritten":          # red number on the platform
            w_px = self.f_px * self.cfg["vision"].get("slot_digit_cm", 4.0) * 1.6 / f
            if w_px < 6 or w_px > 2500:
                return
            cx, cy = self._project(f, r, 4.5)
            patch = cv2.resize(self._hand_digit(n, (40, 40, 215), (196, 198, 200)), (int(w_px), int(w_px)),
                               interpolation=cv2.INTER_AREA)
            self._blit(frame, patch.astype(np.float32) / 255.0, int(cx - w_px / 2), int(cy - w_px / 2))
            return
        w_px = self.f_px * self.card_w / f
        h_px = w_px * 0.668
        if w_px < 6 or w_px > 2500:
            return
        cx, cy = self._project(f, r, 4.5)
        patch = self.factory.label_patch(n)
        patch = cv2.resize(patch, (max(4, int(w_px)), max(3, int(h_px))), interpolation=cv2.INTER_AREA)
        x0, y0 = int(cx - patch.shape[1] / 2), int(cy - patch.shape[0] / 2)
        self._blit(frame, patch.astype(np.float32) / 255.0, x0, y0)

    def _blit(self, frame, img, x0, y0):
        H, W = frame.shape[:2]
        h, w = img.shape[:2]
        x1, y1, x2, y2 = max(0, x0), max(0, y0), min(W, x0 + w), min(H, y0 + h)
        if x2 > x1 and y2 > y1:
            frame[y1:y2, x1:x2] = img[y1 - y0:y2 - y0, x1 - x0:x2 - x0]

    def _draw_bottle(self, frame, n, f, r):
        h_px = self.f_px * self.bottle_h / f
        if h_px < 8 or h_px > 3000:
            return
        bgr, op, sil = self._sprite(n)
        w_px = h_px * bgr.shape[1] / bgr.shape[0]
        size = (max(2, int(round(w_px))), max(2, int(round(h_px))))
        sp = (cv2.resize(bgr, size, interpolation=cv2.INTER_AREA), cv2.resize(op, size, interpolation=cv2.INTER_AREA),
              cv2.resize(sil, size, interpolation=cv2.INTER_AREA), None)
        cx, base_y = self._project(f, r, 0.0)
        x0, y0 = int(cx - size[0] / 2), int(base_y - size[1])
        composite(frame, sp, x0, y0, self.rng)
        if self.cfg["vision"].get("detector") == "handwritten":          # white label, black pen number
            lw = max(3, int(size[0] * 0.9))
            if lw >= 6:
                patch = cv2.resize(self._hand_digit(n, (25, 25, 25), (245, 245, 245)), (lw, lw),
                                   interpolation=cv2.INTER_AREA)
                self._blit(frame, patch.astype(np.float32) / 255.0, int(cx - lw / 2), int(y0 + 0.55 * size[1]))


class SimLink:
    """Drop-in replacement for ArduinoLink."""

    def __init__(self, world, cfg):
        self.w, self.cfg = world, cfg
        self.simulated = True
        self.estopped = False
        self.limit = 10.0
        self.moving = False

    def status(self):
        return {"type": "status", "dist_cm": self.w.ultrasonic(), "batt_adc": self.w.batt_adc, "estop": self.estopped,
                "moving": self.moving, "limit_cm": self.limit, "age_s": 0.0}

    def drive(self, left, right, ms, wait=True):
        if self.estopped:
            return "estop"
        d = self.cfg["drive"]
        self.moving = True
        try:
            reason = self.w.apply_drive(left, right, ms, self.limit, d["speed"], d["turn_speed"])
            time.sleep(ms / 1000.0 / self.w.time_scale)
        finally:
            self.moving = False
        return reason

    def stop(self):
        self.moving = False

    def estop(self):
        self.estopped = True

    def clear_estop(self):
        self.estopped = False
        return True

    def set_limit(self, cm):
        self.limit = max(5.0, float(cm))

    def set_motor_map(self, tokens):
        return True

    def test_motor(self, n, speed, ms):
        return True

    def close(self):
        pass


class SimPCA(NullPCA9685):
    """Servo driver stand-in that tells the world when the gripper closes/opens on the reach poses."""

    def __init__(self, world, cfg):
        super().__init__()
        self.w, self.cfg = world, cfg
        ch = cfg["arm"]["channels"]
        self.grip_ch, self.shoulder_ch = ch["gripper"], ch["shoulder"]
        poses = cfg["arm"]["poses"]
        self.reach_shoulder = [poses["pick_reach"][1], poses["place_reach"][1]]
        self.open_a, self.closed_a = cfg["arm"]["gripper_open"], cfg["arm"]["gripper_closed"]

    def set_angle(self, channel, angle):
        if channel == self.grip_ch:
            prev = self.angles.get(channel, self.open_a)
            sh = self.angles.get(self.shoulder_ch, -99)
            reaching = any(abs(sh - r) <= 12 for r in self.reach_shoulder)
            # works whichever way the gripper servo is mounted (open angle above or below closed angle)
            near = lambda a, b: abs(a - b) <= 1
            if reaching and not near(prev, self.closed_a) and near(angle, self.closed_a):
                self.w.grasp()
            if reaching and not near(prev, self.open_a) and near(angle, self.open_a):
                self.w.release()
        super().set_angle(channel, angle)


class SimCamera:
    def __init__(self, world):
        self.w = world

    def read(self):
        time.sleep(0.04)
        return True, self.w.render()

    def release(self):
        pass
