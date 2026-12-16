"""Handwritten-number vision for the real FEF-AI 4SD bottles and platform.

What the real set-up looks like (from the photos in data/dataset_real/):
  * bottles: clear glass vials, most WITHOUT a cap, a white paper label with a number written in BLACK pen;
  * platform slots: numbers written in RED marker directly on the light-grey platform;
  * everything can be seen at any angle (bottles lying down, platform seen from any side).

So the decision "bottle or slot" is made by INK COLOUR, not by the cap:
    dark ink (black / dark blue) on white paper  -> bottle label
    red ink                                       -> platform slot number
and the digit is read by a rotation-tolerant k-nearest-neighbour reader trained on the user's own handwriting
(tools/train_handwritten.py), so it does not depend on a printed font.

6 and 9 are the same shape turned upside down; the reader keeps them in one class and decides with the list of
numbers that exist (vision.valid_bottles / vision.valid_slots).  If both 6 and 9 exist the number is reported
it cannot be told apart and is not reported: use only one of them, or underline it.
"""
import math

import cv2
import numpy as np

GLYPH = 32
PAIR_69 = "69"


# =============================================================================================== glyphs
def normalise_glyph(mask):
    """Binary ink mask (uint8 0/255) -> 32x32 float glyph, centred, aspect kept."""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    crop = mask[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    h, w = crop.shape
    s = (GLYPH - 6) / float(max(h, w))
    nh, nw = max(1, int(round(h * s))), max(1, int(round(w * s)))
    crop = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_AREA)
    out = np.zeros((GLYPH, GLYPH), np.uint8)
    y0, x0 = (GLYPH - nh) // 2, (GLYPH - nw) // 2
    out[y0:y0 + nh, x0:x0 + nw] = crop
    # make stroke width uniform: thin marker lines and thick pen lines look alike
    out = cv2.dilate((out > 60).astype(np.uint8) * 255, np.ones((2, 2), np.uint8))
    return cv2.GaussianBlur(out, (3, 3), 0)


_HOG = cv2.HOGDescriptor((GLYPH, GLYPH), (16, 16), (8, 8), (8, 8), 12)


def glyph_features(glyph):
    return _HOG.compute(glyph).ravel().astype(np.float32)


def rotate_mask(mask, angle_deg, scale=1.0):
    h, w = mask.shape
    d = int(math.ceil(math.hypot(h, w))) + 4
    canvas = np.zeros((d, d), np.uint8)
    y0, x0 = (d - h) // 2, (d - w) // 2
    canvas[y0:y0 + h, x0:x0 + w] = mask
    M = cv2.getRotationMatrix2D((d / 2, d / 2), angle_deg, scale)
    return cv2.warpAffine(canvas, M, (d, d), flags=cv2.INTER_LINEAR)


# =============================================================================================== reader
class HandDigitReader:
    """kNN on HOG features of rotated glyphs. Labels are '0'..'9' with 6 and 9 merged into '69'."""

    def __init__(self, model_path=None, k=7):
        self.k = k
        self.X = self.y = None
        if model_path is not None:
            d = np.load(str(model_path), allow_pickle=False)
            self.X, self.y = d["X"].astype(np.float32), d["y"].astype(str)
        self.knn = None
        if self.X is not None and len(self.X):
            self._fit()

    def _fit(self):
        self.labels = sorted(set(self.y.tolist()))
        self.ids = np.array([self.labels.index(v) for v in self.y], np.float32)
        self.knn = cv2.ml.KNearest_create()
        self.knn.train(self.X, cv2.ml.ROW_SAMPLE, self.ids)

    @property
    def ready(self):
        return self.knn is not None

    def read(self, mask, valid=None):
        """Return (number, confidence) or (None, 0)."""
        if not self.ready:
            return None, 0.0
        g = normalise_glyph(mask)
        if g is None:
            return None, 0.0
        f = glyph_features(g)[None, :]
        _, _, nb, dist = self.knn.findNearest(f, self.k)
        nb = nb.ravel().astype(int)
        votes = {}
        for i in nb:
            lab = self.labels[i]
            votes[lab] = votes.get(lab, 0) + 1
        lab, cnt = max(votes.items(), key=lambda kv: kv[1])
        conf = cnt / float(self.k)
        if float(dist.ravel()[0]) > 9.0:          # nothing similar in the library: not a digit
            return None, 0.0
        if lab == "x":                              # trained "not a digit" (wood grain, scratches, caps)
            return None, 0.0
        if lab == PAIR_69:
            cands = [n for n in (6, 9) if valid is None or n in valid]
            return (cands[0], conf) if len(cands) == 1 else (None, 0.0)
        n = int(lab)
        if valid is not None and n not in valid:
            return None, 0.0
        return n, conf


# =============================================================================================== detector
def _red_mask(hsv):
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    m = (((H <= 10) | (H >= 165)) & (S >= 70) & (V >= 60)).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def _dark_ink_mask(frame, hsv):
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ink = cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, 31, 18)
    not_red = _red_mask(hsv) == 0
    low_sat = hsv[:, :, 1] < 110
    m = ((ink > 0) & not_red & low_sat).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((2, 2), np.uint8))


def _components(mask, min_size, max_size, min_area):
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask, 8)
    out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        size = max(w, h)
        if size < min_size or size > max_size or a < min_area:
            continue
        out.append((int(x), int(y), int(w), int(h), int(a), (lab[y:y + h, x:x + w] == i).astype(np.uint8) * 255))
    return out


def find_candidates(frame, min_px=10, max_frac=0.85):
    """Ink strokes that may be digits. Returns dicts: kind ('bottle'|'slot'), box [x1,y1,x2,y2], mask, size."""
    H, W = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    V = hsv[:, :, 2]
    max_px = int(max_frac * min(H, W))
    out = []
    # red marker on the platform -> slot
    for x, y, w, h, a, m in _components(_red_mask(hsv), max(min_px, 10), max_px, 25):   # red numbers are big
        out.append({"kind": "slot", "box": [x, y, x + w, y + h], "mask": m, "size": max(w, h), "score": 0.9})
    # dark pen on white paper -> bottle label
    for x, y, w, h, a, m in _components(_dark_ink_mask(frame, hsv), min_px, max_px, 15):
        if x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1:
            continue                                     # cut by the frame edge: table edges, shadows
        pad = int(0.4 * max(w, h)) + 3
        x1, y1, x2, y2 = max(0, x - pad), max(0, y - pad), min(W, x + w + pad), min(H, y + h + pad)
        ring = np.ones((y2 - y1, x2 - x1), bool)
        ring[y - y1:y - y1 + h, x - x1:x - x1 + w] = False
        rv, rs = V[y1:y2, x1:x2][ring], hsv[y1:y2, x1:x2, 1][ring]
        paper = float(np.percentile(rv, 75))
        white = float(((rv > 0.75 * paper) & (rv > 120) & (rs < 60)).mean())
        need = 0.5 if max(w, h) >= 12 else 0.3          # far away the white ring is only a few pixels wide
        if paper < 130 or white < need:                    # not on white paper (wood grain, shadows)
            continue
        box_v = V[y:y + h, x:x + w]
        dark_frac = float((box_v < 0.55 * paper).mean())
        if dark_frac > 0.55:                             # solid dark blob = cap, not a pen stroke
            continue
        ink_v = float(np.median(box_v[m > 0])) if (m > 0).any() else 255
        if ink_v > (0.62 if max(w, h) >= 12 else 0.78) * paper:   # small strokes are blurred to grey
            continue
        out.append({"kind": "bottle", "box": [x, y, x + w, y + h], "mask": m, "size": max(w, h),
                    "score": round(min(1.0, 0.35 + 0.65 * white), 3)})
    return out


class HandwrittenDetector:
    """Drop-in detector for VisionSystem: returns (bottles, markers) like ClassicalDetector."""

    def __init__(self, reader, vcfg, f_px):
        self.reader = reader
        self.v = vcfg
        self.f_px = f_px
        self.valid_b = set(vcfg.get("valid_bottles") or range(vcfg["label_min"], vcfg["label_max"] + 1))
        self.valid_s = set(vcfg.get("valid_slots") or self.valid_b)
        self.min_conf = float(vcfg.get("hand_min_conf", 0.55))

    def detect(self, frame, expect=None, recent_slots=()):
        H, W = frame.shape[:2]
        bottles, markers = [], []
        for c in find_candidates(frame, int(self.v.get("min_detect_px", 6))):
            valid = self.valid_s if c["kind"] == "slot" else self.valid_b
            if c["size"] < int(self.v.get("min_digit_px", 12)):
                n, conf = None, 0.0           # too small to read reliably: only "a bottle may be there"
            else:
                n, conf = self.reader.read(c["mask"], valid)
            if n is not None and conf < self.min_conf:
                n = None
            if c["kind"] == "bottle" and n is None and c["size"] >= int(self.v.get("min_digit_px", 10)) * 2:
                continue        # big enough to read but not a digit: a random mark, not a bottle
            # a small unread pen mark on white paper is still reported: "a bottle is probably there",
            # so the mission can drive closer and read it (allow_unlabeled_approach)
            x1, y1, x2, y2 = c["box"]
            s = c["size"]
            if c["kind"] == "slot":
                rng = self.f_px * float(self.v.get("slot_digit_cm", 4.0)) / max(s, 1)
                markers.append({"box": [x1, y1, x2, y2], "number": n, "number_conf": conf,
                                "score": round(0.4 + 0.5 * conf, 3), "range_cm_est": round(rng, 1)})
            else:
                rng = self.f_px * float(self.v.get("bottle_digit_cm", 0.9)) / max(s, 1)
                # bottle body around the label (label sits in the middle third of the bottle)
                bh = s * float(self.v.get("bottle_height_cm", 6.0)) / float(self.v.get("bottle_digit_cm", 0.9))
                cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                box = [int(max(0, cx - bh * 0.18)), int(max(0, cy - bh * 0.5)),
                       int(min(W - 1, cx + bh * 0.18)), int(min(H - 1, cy + bh * 0.5))]
                bottles.append({"box": box, "full_height_px": bh, "number": n, "number_conf": conf if n else 0.0,
                                "score": round(0.5 + 0.5 * conf, 3) if n else 0.3, "cap_visible": False,
                                "label_box": [x1, y1, x2, y2], "range_cm_est": round(rng, 1)})
        return bottles, markers


class TrackedHandwrittenDetector(HandwrittenDetector):
    """Candidates -> ByteTrack IDs -> read the number only for tracks whose number is not confirmed yet.

    A number is CONFIRMED after `number_vote_min` agreeing reads (default 3) among the first `number_vote_window`
    reads of that track; from then on the reader is not run for that track again. One read of handwriting is not
    trusted on its own - a wrong number would send a bottle to the wrong slot.
    """

    def __init__(self, reader, vcfg, f_px, yolo=None):
        super().__init__(reader, vcfg, f_px)
        from .bytetrack import ByteTracker
        self.trackers = {"bottle": ByteTracker("bottle"), "slot": ByteTracker("slot")}
        self.vote_min = int(vcfg.get("number_vote_min", 3))
        self.vote_window = int(vcfg.get("number_vote_window", 7))
        self.audit_every = int(vcfg.get("number_audit_every", 10))
        self.slot_audit_every = int(vcfg.get("slot_audit_every", 2))
        self.reads = 0                    # reader calls (for statistics / tests)
        self.yolo = yolo

    def reset(self):
        for t in self.trackers.values():
            t.reset()

    def _audit(self, track, cand, valid):
        """Check read of a confirmed track every `audit_every` frames: if the last 3 checks all disagree, the
        confirmation is withdrawn (the ID was handed to a different object, or the first reads were wrong)."""
        every = self.slot_audit_every if track.kind == "slot" else self.audit_every
        if every <= 0 or track.hits % every:
            return
        self.reads += 1
        n, conf = self.reader.read(cand["mask"], valid)
        if n is None or conf < self.min_conf:
            return
        keep = 2 if track.kind == "slot" else 3       # slot cards sit side by side: react faster
        track.audits = (track.audits + [n])[-keep:]
        if len(track.audits) == keep and all(x != track.number for x in track.audits):
            track.number, track.votes, track.audits = None, [], []

    def _read_track(self, track, cand):
        if cand["size"] < int(self.v.get("min_digit_px", 12)):
            return                        # too small yet - read it when the robot is closer
        valid = self.valid_s if track.kind == "slot" else self.valid_b
        if track.number is not None:
            return self._audit(track, cand, valid)
        if len(track.votes) >= self.vote_window:
            track.votes = track.votes[-(self.vote_window - 1):]   # no agreement yet: keep trying on new frames
        self.reads += 1
        n, conf = self.reader.read(cand["mask"], valid)
        if n is None or conf < self.min_conf:
            track.not_digit += 1
            return
        track.votes.append((n, conf))
        counts = {}
        for v, _ in track.votes:
            counts[v] = counts.get(v, 0) + 1
        best, c = max(counts.items(), key=lambda kv: kv[1])
        if c >= self.vote_min and c / len(track.votes) >= 0.6:
            track.number = best

    def observe(self, frame):
        H, W = frame.shape[:2]
        cands = self.yolo.candidates(frame) if self.yolo is not None else find_candidates(
            frame, int(self.v.get("min_detect_px", 6)))
        bottles, markers = [], []
        for kind in ("bottle", "slot"):
            dets = [c for c in cands if c["kind"] == kind]
            for track, c in self.trackers[kind].update(dets):
                self._read_track(track, c)
                if track.number is None and track.not_digit >= 3 and not track.votes:
                    continue              # read several times, never a digit: wood grain / scratch, not an object
                last = track.votes[-1] if track.votes else (None, 0.0)
                share = (sum(1 for v, _ in track.votes if v == track.number) / len(track.votes)) if track.votes else 0.0
                x1, y1, x2, y2 = c["box"]
                s = c["size"]
                common = {"id": track.id, "hits": track.hits, "number": track.number or last[0],
                          "stable_number": track.number, "number_conf": last[1] if track.number is None else max(
                              conf for v, conf in track.votes if v == track.number),
                          "vote_share": round(share, 2), "score": c["score"]}
                if kind == "slot":
                    rng = self.f_px * float(self.v.get("slot_digit_cm", 4.0)) / max(s, 1)
                    markers.append({"box": [x1, y1, x2, y2], "range_cm_est": round(rng, 1), **common})
                else:
                    rng = self.f_px * float(self.v.get("bottle_digit_cm", 0.9)) / max(s, 1)
                    bh = s * float(self.v.get("bottle_height_cm", 6.0)) / float(self.v.get("bottle_digit_cm", 0.9))
                    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                    box = [int(max(0, cx - bh * 0.18)), int(max(0, cy - bh * 0.5)),
                           int(min(W - 1, cx + bh * 0.18)), int(min(H - 1, cy + bh * 0.5))]
                    bottles.append({"box": box, "full_height_px": bh, "cap_visible": False,
                                    "label_box": [x1, y1, x2, y2], "range_cm_est": round(rng, 1), **common})
        return bottles, markers


class YoloCandidates:
    """Optional YOLOv8n plug-in: boxes from a model trained with tools/make_yolo_dataset.py + tools/train_yolo.py
    (classes: bottle_label, slot_number). The ink inside each box is cut out for the same number reader."""

    def __init__(self, model_path, conf=0.35):
        from ultralytics import YOLO
        self.model = YOLO(str(model_path))
        self.conf = conf

    def candidates(self, frame):
        H, W = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        red, dark = _red_mask(hsv), _dark_ink_mask(frame, hsv)
        out = []
        for pred in self.model.predict(source=frame, conf=self.conf, verbose=False):
            for b in pred.boxes or []:
                name = str(pred.names.get(int(b.cls[0].item()), "")).lower()
                if name in ("dod", "ood", "distractor"):
                    continue
                kind = "slot" if ("slot" in name or "spot" in name) else "bottle"
                x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
                x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
                m = (red if kind == "slot" else dark)[y1:y2, x1:x2]
                if m.size == 0 or not (m > 0).any():
                    continue
                out.append({"kind": kind, "box": [x1, y1, x2, y2], "mask": m, "size": max(x2 - x1, y2 - y1),
                            "score": float(b.conf[0].item())})
        return out
