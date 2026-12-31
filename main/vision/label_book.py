"""Which number stands where: labels read at the known places of the vials (D47).

The detector often draws one box round vials standing behind each other; its number is then never read (one box could
hold two labels). But the vial map knows where each vial stands, so the front one can be cut out of the picture by
itself: its height from the map, its sides from the detector's box (0.5 cm of map error would cut a digit off).

A wrong number is worse than none, so (all measured in Webots, 2026-12-22):
- each picture is read from six slightly different cut-outs, and a single digit is refused when the print is as wide as
  two ("12" was read as "1" while 12 was missing from the allowed numbers, see vision.extra_vial_numbers);
- a label counts only while the robot faces the vial (`facing`): turned 13-25 deg away, 8 was read as 1 six times of six;
- the number must show from two distances (the same view twice repeats the same mistake) with a clear majority over all;
- the digits must be big enough (vision.min_digit_px, <= ~42 cm from the camera).
"""
import math
import threading
from collections import Counter

from .printed_digits import find_text_crop


def read_votes(read_vial, min_conf, frame, spot, boxes):
    """Numbers read (or None) from the cut-outs of the vial expected at `spot` = (u, v_top, v_bottom, half width) px."""
    u, v1, v2, hw = spot
    near = [b for b in boxes if abs((b[0] + b[2]) / 2.0 - u) < 1.3 * hw and 0.75 < (b[2] - b[0]) / (2.0 * hw) < 1.35
            and b[1] < v2 and b[3] > v1]
    if not near:
        return []
    b = max(near, key=lambda q: q[2] - q[0])
    w, h, out = b[2] - b[0], v2 - v1, []
    for side in (0.04, 0.12):
        for shift in (-0.06, 0.0, 0.06):
            y1, y2 = v1 + (shift - 0.03) * h, v2 + (shift + 0.03) * h
            crop = frame[max(0, int(y1)):int(y2), max(0, int(b[0] - side * w)):int(b[2] + side * w)]
            n, conf = read_vial(crop) if crop.size else (None, 0.0)
            out.append(int(n) if n is not None and conf >= min_conf and fits_print(crop, int(n)) else None)
    return out


def fits_print(crop, n):
    """Is the print as wide as a number with that many digits? (single digits: under 0.85 of their height)"""
    t = find_text_crop(crop)
    if t is None or not t.size:
        return True
    gh = (t.shape[0] - 4) / 2.0                          # undo find_text_crop's padding
    wide = (t.shape[1] - 4 - 1.2 * gh) / max(gh, 1.0)
    return wide < 0.95 if n < 10 else wide > 0.85


def decide(votes, need=5, share=0.8):
    """The number most votes agree on, or None. "1" or "2" are cut-off readings once "12" was read."""
    c = Counter(v for v in votes if v is not None)
    for a in [k for k in c if k >= 10 and c[k] >= 2]:
        for b in [k for k in c if k < 10 and str(k) in str(a)]:
            c[a] += c.pop(b)
    if not c:
        return None
    n, k = c.most_common(1)[0]
    return n if k >= need and k / sum(c.values()) >= share else None


def facing(pose, xy):
    """Does the robot stand straight in front of the vial at `xy`, looking at it?"""
    off = (pose[2] + 180.0) % 360.0 - 180.0
    side = math.degrees(math.atan2(xy[0] - pose[0], xy[1] - pose[1]))
    return abs(off) <= 7.0 and abs(side) <= 8.0


class LabelBook:
    """Votes per vial place (odometry cm). Filled by the vision thread, read by the mission."""
    same_cm = 6.0                                        # the same vial
    view_cm = 2.0                                        # the same view: replaces the older reading, never adds to it

    def __init__(self):
        self.lock = threading.Lock()
        self.clear()

    def clear(self):
        with self.lock:
            self.places = []                             # [x, y, [(robot x, robot y, votes)]]

    def _at(self, xy):
        d = [(math.hypot(p[0] - xy[0], p[1] - xy[1]), p) for p in self.places]
        e, p = min(d, key=lambda t: t[0], default=(99.0, None))
        return p if e <= self.same_cm else None

    def _is_view(self, w, eye):
        return math.hypot(w[0] - eye[0], w[1] - eye[1]) < self.view_cm

    def add(self, xy, votes, eye):
        """`eye` = where the robot stood (odometry x, y). Also kept when nothing was read: that view is done."""
        with self.lock:
            p = self._at(xy)
            if p is None:
                p = [xy[0], xy[1], []]
                self.places.append(p)
            p[0], p[1] = xy
            p[2] = [w for w in p[2] if not self._is_view(w, eye)] + [(eye[0], eye[1], list(votes))]

    def looked(self, xy, eye):
        """Was the label already looked at from here?"""
        with self.lock:
            p = self._at(xy)
            return p is not None and any(self._is_view(w, eye) for w in p[2])

    def number(self, xy):
        """The confirmed number of the vial at `xy`, or None."""
        with self.lock:
            p = self._at(xy)
            if p is None:
                return None
            n = decide([v for w in p[2] for v in w[2]])
            return n if n is not None and sum(n in w[2] for w in p[2]) >= 2 else None

    def unfinished(self, wanted):
        """Places worth going back to: a wanted number was read there, or something was read but not confirmed yet."""
        with self.lock:
            at = [(p[0], p[1]) for p in self.places if any(v is not None for w in p[2] for v in w[2])]
        return [q for q in at if self.number(q) is None or self.number(q) in wanted]

    def forget(self, xy):
        with self.lock:
            p = self._at(xy)
            if p is not None:
                self.places.remove(p)
