"""ByteTrack multi-object tracker (Zhang et al., 2022), small NumPy implementation - no extra packages.

Each track holds a constant-velocity Kalman filter on (cx, cy, aspect, height). Every frame:
  1. predict all tracks;
  2. match HIGH-score detections to tracks by IoU (Hungarian-free greedy matching, fine for a handful of objects);
  3. match the remaining LOW-score detections to the still-unmatched tracks (this is ByteTrack's key idea: a faint
     or partly hidden object keeps its ID instead of being dropped);
  4. tracks unmatched for `max_lost` frames are removed; unmatched high-score detections start new tracks.

A persistent `track_id` is what the rest of the robot uses: the number on an object is read for a NEW track and
then stored on the track (see VisionSystem), so the reader does not run on every frame.

Because this robot turns on the spot, boxes can jump far between frames. An optional centre-distance fallback
(centre_frac > 0) can keep IDs through such jumps, but it is off by default: after a turn a new ID (and a fresh
read) is safer than an ID - and its number - jumping to the neighbouring slot card.
"""
import itertools

import numpy as np


def iou_matrix(a, b):
    """a: (N,4), b: (M,4) boxes x1,y1,x2,y2 -> (N,M) IoU."""
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)), np.float32)
    a = np.asarray(a, np.float32)[:, None, :]
    b = np.asarray(b, np.float32)[None, :, :]
    x1 = np.maximum(a[..., 0], b[..., 0])
    y1 = np.maximum(a[..., 1], b[..., 1])
    x2 = np.minimum(a[..., 2], b[..., 2])
    y2 = np.minimum(a[..., 3], b[..., 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area_a = (a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1])
    area_b = (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1])
    return inter / np.maximum(area_a + area_b - inter, 1e-6)


def greedy_match(score, thresh):
    """Greedy assignment on a score matrix (higher is better). Returns (pairs, unmatched_rows, unmatched_cols)."""
    pairs, used_r, used_c = [], set(), set()
    if score.size:
        order = np.dstack(np.unravel_index(np.argsort(-score, axis=None), score.shape))[0]
        for r, c in order:
            if score[r, c] < thresh:
                break
            if r in used_r or c in used_c:
                continue
            pairs.append((int(r), int(c)))
            used_r.add(r)
            used_c.add(c)
    rows = [r for r in range(score.shape[0]) if r not in used_r]
    cols = [c for c in range(score.shape[1]) if c not in used_c]
    return pairs, rows, cols


class KalmanBox:
    """Constant-velocity Kalman filter on [cx, cy, a, h] (+ velocities), as in ByteTrack/DeepSORT."""
    _F = np.eye(8, dtype=np.float32)
    _F[:4, 4:] = np.eye(4)
    _H = np.eye(4, 8, dtype=np.float32)

    def __init__(self, box):
        self.x = np.zeros(8, np.float32)
        self.x[:4] = self._to_xyah(box)
        h = self.x[3]
        self.P = np.diag([2 * 0.05 * h, 2 * 0.05 * h, 1e-2, 2 * 0.05 * h,
                          10 * 0.0125 * h, 10 * 0.0125 * h, 1e-5, 10 * 0.0125 * h]).astype(np.float32) ** 2

    @staticmethod
    def _to_xyah(b):
        x1, y1, x2, y2 = b
        w, h = max(x2 - x1, 1.0), max(y2 - y1, 1.0)
        return np.array([x1 + w / 2, y1 + h / 2, w / h, h], np.float32)

    def box(self):
        cx, cy, a, h = self.x[:4]
        w = a * h
        return [float(cx - w / 2), float(cy - h / 2), float(cx + w / 2), float(cy + h / 2)]

    def predict(self):
        h = max(float(self.x[3]), 1.0)
        q = np.array([0.05 * h, 0.05 * h, 1e-2, 0.05 * h, 0.0125 * h, 0.0125 * h, 1e-5, 0.0125 * h], np.float32) ** 2
        self.x = self._F @ self.x
        self.P = self._F @ self.P @ self._F.T + np.diag(q)

    def update(self, box):
        z = self._to_xyah(box)
        h = max(float(self.x[3]), 1.0)
        R = np.diag(np.array([0.05 * h, 0.05 * h, 1e-1, 0.05 * h], np.float32) ** 2)
        S = self._H @ self.P @ self._H.T + R
        K = self.P @ self._H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - self._H @ self.x)
        self.P = (np.eye(8, dtype=np.float32) - K @ self._H) @ self.P


class Track:
    _ids = itertools.count(1)

    def __init__(self, det, kind):
        self.id = next(Track._ids)
        self.kind = kind
        self.kf = KalmanBox(det["box"])
        self.hits = 1
        self.age = 0
        self.lost = 0
        self.det = det
        self.votes = []              # (number, confidence) from the number reader
        self.number = None           # confirmed number (set once, then the reader stops for this track)
        self.not_digit = 0           # reads that found no digit (wood grain, scratches...)
        self.audits = []             # periodic check reads after confirmation

    def predict(self):
        self.kf.predict()
        self.age += 1

    def update(self, det):
        self.kf.update(det["box"])
        self.det = det
        self.hits += 1
        self.lost = 0


class ByteTracker:
    def __init__(self, kind, high=0.5, low=0.1, match_iou=0.2, max_lost=30, centre_frac=0.0):
        self.kind = kind
        self.high, self.low = high, low
        self.match_iou = match_iou
        self.max_lost = max_lost
        self.centre_frac = centre_frac
        self.tracks = []

    def reset(self):
        self.tracks = []

    def _centre_score(self, tracks, dets):
        """Similarity from centre distance, for boxes that jumped (robot turned)."""
        s = np.zeros((len(tracks), len(dets)), np.float32)
        for i, t in enumerate(tracks):
            tb = t.det["box"]
            tc = ((tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2)
            size_t = max(tb[2] - tb[0], tb[3] - tb[1], 1)
            for j, d in enumerate(dets):
                b = d["box"]
                size_d = max(b[2] - b[0], b[3] - b[1], 1)
                if not 0.5 <= size_d / size_t <= 2.0:
                    continue
                dist = np.hypot((b[0] + b[2]) / 2 - tc[0], (b[1] + b[3]) / 2 - tc[1])
                lim = self.centre_frac * 4 * size_t
                if dist < lim:
                    s[i, j] = 1.0 - dist / lim
        return s

    def update(self, dets):
        """dets: dicts with 'box' and 'score'. Returns list of (track, det) matched this frame."""
        for t in self.tracks:
            t.predict()
        hi = [d for d in dets if d["score"] >= self.high]
        lo = [d for d in dets if self.low <= d["score"] < self.high]
        out = []

        pool = list(self.tracks)
        pairs, un_t, un_d = greedy_match(iou_matrix([t.kf.box() for t in pool], [d["box"] for d in hi]), self.match_iou)
        for ti, di in pairs:
            pool[ti].update(hi[di])
            out.append((pool[ti], hi[di]))
        rest_t = [pool[i] for i in un_t]
        rest_hi = [hi[i] for i in un_d]

        # second association: low-score detections keep existing tracks alive (ByteTrack)
        pairs, un_t2, _ = greedy_match(iou_matrix([t.kf.box() for t in rest_t], [d["box"] for d in lo]), self.match_iou)
        for ti, di in pairs:
            rest_t[ti].update(lo[di])
            out.append((rest_t[ti], lo[di]))
        rest_t = [rest_t[i] for i in un_t2]

        # optional fallback: centre distance for jumps caused by the robot turning. OFF by default: with a row of
        # similar slot cards a turn shifts every box and the nearest centre can belong to the NEIGHBOURING card.
        score = self._centre_score(rest_t, rest_hi) if self.centre_frac > 0 else np.zeros((len(rest_t), len(rest_hi)))
        pairs, un_t3, un_d3 = greedy_match(score, 0.05)
        for ti, di in pairs:
            rest_t[ti].kf = KalmanBox(rest_hi[di]["box"])
            rest_t[ti].update(rest_hi[di])
            out.append((rest_t[ti], rest_hi[di]))
        for i in un_t3:
            rest_t[i].lost += 1
        for i in un_d3:
            t = Track(rest_hi[i], self.kind)
            self.tracks.append(t)
            out.append((t, rest_hi[i]))
        self.tracks = [t for t in self.tracks if t.lost <= self.max_lost]
        return out
