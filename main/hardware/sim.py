"""Hardware-free simulation (python run.py --simulate).

A small 2-D arena with numbered bottles and a numbered platform.  The simulated camera renders frames with the
same bottle sprites used for the training data, so the REAL vision pipeline (detector, number reader, tracker),
mission and safety layers run unchanged; only the Arduino link, PCA9685 and camera are replaced.

Coordinates in cm: x to the right, y forward.  Heading psi in degrees, 0 = +y, a right turn increases psi.
"""
import json
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from ..core.settings import ROOT, turn_deg
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.data.generate_dataset import BottleFactory, composite  # noqa: E402

from .pca9685 import NullPCA9685  # noqa: E402


def _load_workbench_map():
    p = ROOT / "data" / "workbench_map.json"
    if not p.exists():
        return None
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return None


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
        wb = _load_workbench_map()
        cyl_r = float(((wb or {}).get("cylinder") or {}).get("radius_cm", 22.09))
        # Solid metal radiator arch sits strictly inside the workbench's outer drop-spot rim (~21.5 cm)
        self.radiator_r = max(12.0, cyl_r - 2.5)
        wb_nodes = {int(node["id"]): node for node in ((wb or {}).get("nodes") or [])
                    if node.get("x_cm") is not None and node.get("y_cm") is not None}
        self.slot_x = {}
        self.slot_y = {}
        self.slot_normal = {}
        fallback_idx = 0
        for i, n in enumerate(self.slot_numbers):
            node = wb_nodes.get(int(n))
            if node is not None:
                sx = float(node["x_cm"])
                sy = self.platform_y - float(node["y_cm"])
                rad = max(1e-3, math.hypot(sx, sy - self.platform_y))
                self.slot_x[n] = sx
                self.slot_y[n] = sy
                self.slot_normal[n] = (sx / rad, (sy - self.platform_y) / rad)
            elif wb_nodes:
                # Extra fallback IDs beyond workbench arc sit to the right outside the solid radiator
                sx = cyl_r + 8.0 + fallback_idx * self.slot_pitch
                fallback_idx += 1
                self.slot_x[n] = sx
                self.slot_y[n] = self.platform_y
                self.slot_normal[n] = (0.0, -1.0)
            else:
                self.slot_x[n] = (i - (len(self.slot_numbers) - 1) / 2) * self.slot_pitch
                self.slot_y[n] = self.platform_y
                self.slot_normal[n] = (0.0, -1.0)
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
        self.drive_cfg = cfg["drive"]

    # ------------------------------------------------------------------ layout
    def _layout(self, numbers):
        pts = []
        for n in numbers:
            for _ in range(500):
                r, a = self.rng.uniform(40, 85), self.rng.uniform(0, 2 * math.pi)
                p = (r * math.sin(a), r * math.cos(a))
                if p[1] > self.platform_y - 25:            # keep clear of the platform
                    continue
                if math.hypot(p[0], p[1] - self.platform_y) < self.radiator_r + 14.0:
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
            # Solid metal radiator semicircle centered at (0, platform_y)
            dx, dy = self.x, self.y - self.platform_y
            b = dx * s + dy * c
            c0 = dx * dx + dy * dy - self.radiator_r * self.radiator_r
            disc = b * b - c0
            if disc >= 0.0:
                sq = math.sqrt(disc)
                for t in (-b - sq, -b + sq):
                    if t > 0.0 and (self.y + t * c) <= self.platform_y + 1.0:
                        best = min(best, t - 2.0)
            if c > 0.15 and self.slot_x:                 # rear platform wing line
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
            if ms > 0 and left != right:          # same start-up loss as the app's turn model (drive.turn_ramp_ms)
                ang *= turn_deg(self.drive_cfg, ms) / (self.turn_deg_s * ms / 1000.0)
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
                in_radiator = ny <= self.platform_y + 1.0 and math.hypot(nx, ny - self.platform_y) < self.radiator_r + 4.0
                if hit or in_radiator:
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
            slot_y = self.slot_y.get(n, self.platform_y)
            if slot_x is not None and math.hypot(rx - slot_x, ry - slot_y) < 6.0:
                self.placed[n] = n
            else:                                        # not at its own slot: it falls on the floor
                self.dropped_wrong.append(n)
                ry = min(ry, self.platform_y - 6)
                dist = math.hypot(rx, ry - self.platform_y)
                if dist < self.radiator_r + 3.0:
                    scale = (self.radiator_r + 4.0) / max(dist, 1e-3)
                    rx, ry = rx * scale, self.platform_y + (ry - self.platform_y) * scale
                self.bottles[n] = (rx, ry)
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
                    items.append((f, "b", n, r, 1.0))
            # Solid curved metallic radiator arch panels at (0, platform_y), radius self.radiator_r
            n_seg = 24
            for i in range(n_seg):
                a0 = math.pi * i / n_seg
                a1 = math.pi * (i + 1) / n_seg
                am = 0.5 * (a0 + a1)
                fm, _ = self._rel(self.radiator_r * math.cos(am), self.platform_y - self.radiator_r * math.sin(am))
                if fm > 3.0:
                    items.append((fm + 0.02, "rad", a0, a1, i))
            # Slot cards positioned on the workbench outer drop-spot rim
            for n, sx in self.slot_x.items():
                sy = self.slot_y.get(n, self.platform_y)
                f, r = self._rel(sx, sy)
                if f <= 4.0:
                    continue
                nx, ny = self.slot_normal.get(n, (0.0, -1.0))
                vx, vy = self.x - sx, self.y - sy
                vd = max(1e-3, math.hypot(vx, vy))
                facing = (nx * vx + ny * vy) / vd
                if facing >= 0.25:
                    items.append((f, "m", n, r, facing))
            items.sort(key=lambda t: -t[0])
            for _, kind, a, b, c_arg in items:
                if kind == "rad":
                    self._draw_radiator_strip(frame, a, b, int(c_arg))
                elif kind == "m":
                    self._draw_card(frame, a, _, b, c_arg)
                else:
                    self._draw_bottle(frame, a, _, b)
            frame += self.rng.normal(0, 0.008, frame.shape).astype(np.float32)
            return (np.clip(frame, 0, 1) * 255).astype(np.uint8)

    def _draw_radiator_strip(self, frame, a0, a1, idx):
        x0, y0 = self.radiator_r * math.cos(a0), self.platform_y - self.radiator_r * math.sin(a0)
        x1, y1 = self.radiator_r * math.cos(a1), self.platform_y - self.radiator_r * math.sin(a1)
        f0, r0 = self._rel(x0, y0)
        f1, r1 = self._rel(x1, y1)
        if f0 <= 2.5 and f1 <= 2.5:
            return
        f0, f1 = max(f0, 2.5), max(f1, 2.5)
        pts = [self._project(f0, r0, 0.0), self._project(f0, r0, 9.0),
               self._project(f1, r1, 9.0), self._project(f1, r1, 0.0)]
        poly = np.array(pts, np.int32)
        shade = 0.26 + 0.08 * math.sin(0.5 * (a0 + a1)) + (0.03 if idx % 2 == 0 else -0.02)
        col = (shade + 0.03, shade + 0.01, shade - 0.01)      # cool steel BGR
        cv2.fillPoly(frame, [poly], col)
        cv2.line(frame, (int(pts[0][0]), int(pts[0][1])), (int(pts[1][0]), int(pts[1][1])),
                 (0.18, 0.20, 0.22), 1, cv2.LINE_AA)
        cv2.line(frame, (int(pts[1][0]), int(pts[1][1])), (int(pts[2][0]), int(pts[2][1])),
                 (0.45, 0.44, 0.42), 1, cv2.LINE_AA)

    def _hand_digit(self, n, ink, paper, size=96):
        """A handwritten-looking number (script font) on a patch - like the real labels."""
        img = np.zeros((size, size, 3), np.uint8)
        img[:] = paper
        t = str(n)
        sc = 2.4 if len(t) == 1 else 1.5
        (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SCRIPT_SIMPLEX, sc, 5)
        cv2.putText(img, t, ((size - tw) // 2, (size + th) // 2), cv2.FONT_HERSHEY_SCRIPT_SIMPLEX, sc, ink, 5, cv2.LINE_AA)
        return img

    def _draw_card(self, frame, n, f, r, facing=1.0):
        f_scale = max(0.48, min(1.0, facing))
        if self.cfg["vision"].get("detector") == "handwritten":          # red number on the outer rim
            # Script font glyphs occupy ~60.5% of the square patch height, so 1.653x patch = true slot_digit_cm digit height
            h_px = self.f_px * self.cfg["vision"].get("slot_digit_cm", 4.0) * 1.653 / f
            w_px = h_px * 0.72 * f_scale
            if h_px < 6 or w_px < 5 or h_px > 2500:
                return
            cx, cy = self._project(f, r, 3.8)
            patch = cv2.resize(self._hand_digit(n, (40, 40, 215), (196, 198, 200)), (int(w_px), int(h_px)),
                               interpolation=cv2.INTER_AREA)
            self._blit(frame, patch.astype(np.float32) / 255.0, int(cx - w_px / 2), int(cy - h_px / 2))
            return
        w_full = self.f_px * self.card_w / f
        w_px = w_full * f_scale
        h_px = w_full * 0.668
        if w_px < 5 or h_px < 5 or h_px > 2500:
            return
        cx, cy = self._project(f, r, 3.8)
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

    def set_proximity(self, mask):
        return True                            # the simulated table has no edges to fall off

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
