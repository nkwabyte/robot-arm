"""Vision: finds the numbered sample bottles (and numbered platform markers), reads their numbers.

Detector options
  * ClassicalDetector  - OpenCV only, needs no trained weights.  Looks for the black cap and for the
                         numbered label, and pairs them using the bottle's geometry (measured on the
                         supplied bottle photo).  A label is reported as a platform *marker* only when
                         (a) its card has the configured slot-card colour, or (b) the place where a cap
                         would be is in view and holds no cap.  A label whose cap position is outside
                         the picture (camera close to a bottle) is ambiguous: it is a slot when it stands
                         in a row of labels or its number was just seen as a slot; otherwise it is a
                         bottle only if it carries the number of the bottle being approached (AUTO) or
                         the operator is driving (MANUAL, nothing carried); else a slot.
  * YOLO (optional)    - if `ultralytics` and output/models/bottle_yolo.pt exist (trained with
                         tools/train_yolo.py on the generated dataset), boxes + numbers come from it
                         and the classical reader cross-checks the label.

Every frame goes through VisionSystem.inspect() -> observation dict (see below), the same structure the
simulator produces, so the mission logic is identical in simulation and on the robot.
"""
import math
import threading
import time
from collections import Counter, deque
from collections.abc import Callable
from pathlib import Path
from typing import Any

import cv2

cv2.setNumThreads(3)        # Raspberry Pi 5: leave 1 core free for Flask, serial polling & mission loop
import numpy as np

from ..core.settings import resolve
from .digits import DigitReader
from .handwritten import HandDigitReader, TrackedHandwrittenDetector, YoloCandidates
from .printed_digits import PrintedDigitReader
from .seq_ocr import CompositeDigitReader, SeqLabelOCR
from .vial_detector import TrackedVialDetector, load_box_backend
from .vial_embedder import VialEmbedVerifier

try:
    from ultralytics import YOLO
except Exception:                                    # pragma: no cover
    YOLO = None

# ---- bottle geometry from the supplied photo (cap width = 484 px, label text height = 121 px) ------
CAP_W_PER_TEXT_H = 4.0          # cap width / digit height
CAP_BOTTOM_ABOVE_LABEL = 6.14   # (label centre y - cap bottom y) / digit height
BOTTLE_H_PER_CAP_W = 3.062      # bottle bbox height / cap width
CAP_TOP_PAD = 0.0227            # (cap blob top - bottle top) / cap width
CARD_W_PER_TEXT_H = 2.57
CARD_H_PER_TEXT_H = 1.72
CARD_CY_OFFSET = 0.066          # text centre is this much (x text h) below card centre


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


class ClassicalDetector:
    def __init__(self, reader, label_min=1, label_max=20, slot_card_hsv=None):
        self.reader = reader
        self.max_digits = len(str(label_max))
        self.card_hsv = None
        if slot_card_hsv:
            self.card_hsv = (np.array(slot_card_hsv["lower"], np.uint8), np.array(slot_card_hsv["upper"], np.uint8))

    def _is_coloured_card(self, frame, card):
        """True when the paper around the digits has the configured slot-card colour."""
        x1, y1, x2, y2 = card
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return False
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        paper = hsv[hsv[:, :, 2] > np.percentile(hsv[:, :, 2], 40)]        # bright pixels = the paper
        if paper.size == 0:
            return False
        inside = np.all((paper >= self.card_hsv[0]) & (paper <= self.card_hsv[1]), axis=1)
        return float(inside.mean()) > 0.5

    @staticmethod
    def _in_card_row(L, labels):
        """Slot cards stand side by side on the platform: another label of the same size on the same line,
        within a few card widths, means this label is (very likely) a slot card, not a bottle."""
        th = L["th"]
        x1, y1, x2, y2 = L["card"]
        cy = (y1 + y2) / 2
        for o in labels:
            if o is L:
                continue
            ox1, oy1, ox2, oy2 = o["card"]
            if abs(o["th"] - th) > 0.25 * th or abs((oy1 + oy2) / 2 - cy) > 0.5 * th:
                continue
            gap = max(ox1 - x2, x1 - ox2)
            if -0.2 * th <= gap <= 6.0 * th:
                return True
        return False

    @staticmethod
    def _cap_region_in_view(L, lcy):
        """Is the place where this label's cap would be inside the picture?"""
        th = L["th"]
        return lcy - (CAP_BOTTOM_ABOVE_LABEL + 1.9) * th >= 0

    # -- caps ----------------------------------------------------------------------------------
    def find_caps(self, g):
        H, W = g.shape
        p99 = float(np.percentile(g, 99))
        thr = float(np.clip(0.33 * p99, 35, 95))
        dark = (g < thr).astype(np.uint8)
        dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        caps = []
        for i in range(1, n):
            x, y, w, h, a = st[i]
            if w < 12 or w > 0.6 * W or h < 5:
                continue
            asp = w / h
            if not (1.3 <= asp <= 3.6) or a / (w * h) < 0.60:
                continue
            caps.append((int(x), int(y), int(w), int(h)))
        return caps

    # -- labels --------------------------------------------------------------------------------
    def find_label_candidates(self, g, frame):
        H, W = g.shape
        p1, p99 = float(np.percentile(g, 1)), float(np.percentile(g, 99))
        k = 25 if max(H, W) < 400 else 41
        bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        thr = max(25.0, 0.22 * (p99 - p1))
        m = (bh > thr).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        comps = []
        for i in range(1, n):
            x, y, w, h, a = st[i]
            if h < 8 or h > 0.45 * H or w < 2:
                continue
            if not (0.12 <= w / h <= 2.0) or a < 15 or a / (w * h) < 0.25:
                continue
            comps.append((int(x), int(y), int(w), int(h)))
        comps.sort(key=lambda c: c[0])
        groups, used = [], set()
        for i, c in enumerate(comps):
            if i in used:
                continue
            grp = [c]
            used.add(i)
            for j in range(i + 1, len(comps)):
                if j in used or len(grp) >= self.max_digits:
                    continue
                d = comps[j]
                last = grp[-1]
                hh = max(last[3], d[3])
                gap = d[0] - (last[0] + last[2])
                if abs(last[3] - d[3]) <= 0.25 * hh and abs((last[1] + last[3] / 2) - (d[1] + d[3] / 2)) <= 0.2 * hh \
                        and -0.2 * hh <= gap <= 0.9 * hh:
                    grp.append(d)
                    used.add(j)
            groups.append(grp)
        out = []
        for grp in groups:
            x1 = min(c[0] for c in grp)
            y1 = min(c[1] for c in grp)
            x2 = max(c[0] + c[2] for c in grp)
            y2 = max(c[1] + c[3] for c in grp)
            th = y2 - y1
            if th < 8:
                continue
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            card_w = max(CARD_W_PER_TEXT_H * th, 1.45 * (x2 - x1))
            card_h = CARD_H_PER_TEXT_H * th
            ccy = cy - CARD_CY_OFFSET * th
            card = [int(cx - card_w / 2), int(ccy - card_h / 2), int(cx + card_w / 2), int(ccy + card_h / 2)]
            cx1, cy1 = max(0, card[0]), max(0, card[1])
            cx2, cy2 = min(W, card[2]), min(H, card[3])
            if cx2 - cx1 < 12 or cy2 - cy1 < 10:
                continue
            roi = g[cy1:cy2, cx1:cx2]
            t, _ = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            bright, ink = roi[roi > t], roi[roi <= t]
            if bright.size < 0.5 * roi.size or ink.size < 0.04 * roi.size:
                continue
            contrast = float(np.median(bright) - np.median(ink))
            ref = max(p99, 60.0)
            if contrast < 0.28 * ref or float(bright.std()) > 0.15 * ref:
                continue
            out.append({"text_box": [x1, y1, x2, y2], "card": [cx1, cy1, cx2, cy2], "th": th,
                        "contrast": contrast, "paper": float(np.median(bright))})
        return out

    @staticmethod
    def _inferred_cap(g, L, lcx, lcy):
        H, W = g.shape
        th = L["th"]
        cap_w, cap_h = CAP_W_PER_TEXT_H * th, 1.89 * th
        bottom = lcy - CAP_BOTTOM_ABOVE_LABEL * th
        cx1, cx2 = lcx - 0.3 * cap_w, lcx + 0.3 * cap_w
        cy1, cy2 = bottom - 0.8 * cap_h, bottom - 0.2 * cap_h
        if cx1 < 0 or cy1 < 0 or cx2 > W or cy2 > H or cx2 - cx1 < 4 or cy2 - cy1 < 3:
            return False
        roi = g[int(cy1):int(cy2), int(cx1):int(cx2)]
        if roi.size == 0:
            return False
        return float(roi.mean()) < 0.3 * L["paper"] and float(roi.std()) < 0.15 * L["paper"]

    # -- full detection ------------------------------------------------------------------------
    def detect(self, frame, expect=None, recent_slots=()):
        """expect: "slot", "bottle", ("bottle", N) or None - what the robot is looking for; decides labels
        whose cap is out of view. ("bottle", N) accepts only bottle N, so a lone slot card can never start
        an approach as a phantom bottle.
        recent_slots: numbers seen as slot cards in the last few seconds (a lone card filling the picture
        right after the robot saw the platform is still that card, not a bottle)."""
        H, W = frame.shape[:2]
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        caps = self.find_caps(g)
        labels = self.find_label_candidates(g, frame)
        bottles, markers, used_caps = [], [], set()
        read_labels = []
        for L in labels:
            if L["th"] < 9:
                continue
            x1, y1, x2, y2 = L["card"]
            pad_x, pad_y = int(0.05 * (x2 - x1)), int(0.05 * (y2 - y1))
            crop = frame[max(0, y1 - pad_y):min(H, y2 + pad_y), max(0, x1 - pad_x):min(W, x2 + pad_x)]
            res = self.reader.read(crop)
            if res.number is None or res.conf < 0.35:
                continue
            read_labels.append((L, res))
        read_labels.sort(key=lambda t: -t[0]["th"])
        for L, res in read_labels:
            th = L["th"]
            lcx = (L["card"][0] + L["card"][2]) / 2
            lcy = (L["card"][1] + L["card"][3]) / 2
            best, best_d = None, 1e9
            for ci, (cx, cy, cw, ch) in enumerate(caps):
                if ci in used_caps:
                    continue
                if not (3.0 * th <= cw <= 5.4 * th):
                    continue
                ccx = cx + cw / 2
                dx = abs(ccx - lcx)
                dy = (lcy - (cy + ch)) - CAP_BOTTOM_ABOVE_LABEL * th
                if dx > 1.0 * th + 0.1 * cw or abs(dy) > 1.3 * th:
                    continue
                d = dx + abs(dy)
                if d < best_d:
                    best, best_d = ci, d
            coloured = self.card_hsv is not None and self._is_coloured_card(frame, L["card"])
            if best is not None and not coloured:
                used_caps.add(best)
                cx, cy, cw, ch = caps[best]
                bx1 = cx - 0.0124 * cw
                bx2 = cx + cw * 1.002
                by1 = cy - CAP_TOP_PAD * cw
                by2 = by1 + BOTTLE_H_PER_CAP_W * cw
                box = [int(max(0, bx1)), int(max(0, by1)), int(min(W - 1, bx2)), int(min(H - 1, by2))]
                bottles.append({"box": box, "full_height_px": BOTTLE_H_PER_CAP_W * cw, "number": res.number,
                                "number_conf": res.conf, "score": round(0.5 + 0.5 * res.conf, 3),
                                "cap_visible": True, "label_box": list(L["card"])})
                continue
            if self.card_hsv is not None:
                # slot cards are printed on coloured paper: the colour decides, nothing else
                is_slot = coloured
            elif self._inferred_cap(g, L, lcx, lcy):
                is_slot = False                      # a cap-dark area above the label: bottle
            elif self._cap_region_in_view(L, lcy):
                is_slot = True                       # we can see where a cap would be, and there is none
            else:                                    # cap position out of the picture: ambiguous
                kind, want = expect if isinstance(expect, tuple) else (expect, None)
                if kind == "bottle" and want is not None and res.number == want:
                    is_slot = False                  # the bottle being approached (number read with its cap)
                elif self._in_card_row(L, labels) or res.number in recent_slots:
                    is_slot = True                   # in a row of labels / number just seen as a slot card
                else:
                    is_slot = not (kind == "bottle" and want is None)
            if is_slot:
                markers.append({"box": list(L["card"]), "number": res.number, "number_conf": res.conf,
                                "score": round(0.4 + 0.5 * res.conf, 3)})
            else:
                # bottle whose cap is hidden (dark floor) or outside the picture (camera close to the bottle)
                cw = CAP_W_PER_TEXT_H * th
                by2 = lcy + (1.0 - 0.663) * BOTTLE_H_PER_CAP_W * cw
                by1 = by2 - BOTTLE_H_PER_CAP_W * cw
                box = [int(max(0, lcx - cw / 2)), int(max(0, by1)), int(min(W - 1, lcx + cw / 2)), int(min(H - 1, by2))]
                bottles.append({"box": box, "full_height_px": BOTTLE_H_PER_CAP_W * cw, "number": res.number,
                                "number_conf": res.conf, "score": round(0.4 + 0.4 * res.conf, 3),
                                "cap_visible": False, "label_box": list(L["card"])})
        # caps with no readable label: a bottle whose number is not (yet) visible
        for ci, (cx, cy, cw, ch) in enumerate(caps):
            if ci in used_caps or cw < 18:
                continue
            by1 = cy - CAP_TOP_PAD * cw
            box = [int(max(0, cx - 0.0124 * cw)), int(max(0, by1)), int(min(W - 1, cx + cw * 1.002)),
                   int(min(H - 1, by1 + BOTTLE_H_PER_CAP_W * cw))]
            if box[3] - box[1] < 1.8 * cw:
                continue                      # cut off by the bottom of the frame: too uncertain
            bottles.append({"box": box, "full_height_px": BOTTLE_H_PER_CAP_W * cw, "number": None,
                            "number_conf": 0.0, "score": 0.25, "cap_visible": True, "label_box": None})
        return bottles, markers


class YoloDetector:
    """Optional: numbered-bottle detector trained on the generated YOLO dataset (class = number-1)."""

    def __init__(self, model_path, conf, reader):
        self.model = YOLO(str(model_path))
        self.conf = conf
        self.reader = reader

    def detect(self, frame):
        H, W = frame.shape[:2]
        bottles = []
        for pred in self.model.predict(source=frame, conf=self.conf, verbose=False):
            if pred.boxes is None:
                continue
            for b in pred.boxes:
                cls = int(b.cls[0].item())
                name = str(pred.names.get(cls, cls))
                x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
                number = int(name) if name.isdigit() else cls + 1
                conf = float(b.conf[0].item())
                # label sits at 57-77 % of the bottle height in the photo: cross-check with the reader
                bh = y2 - y1
                ly1, ly2 = int(y1 + 0.56 * bh), int(y1 + 0.78 * bh)
                crop = frame[max(0, ly1):min(H, ly2), max(0, x1):min(W, x2)]
                res = self.reader.read(crop) if crop.size else None
                agree = res is not None and res.number == number
                bottles.append({"box": [x1, y1, x2, y2], "full_height_px": float(bh), "number": number,
                                "number_conf": conf if agree or res is None or res.number is None else conf * 0.6,
                                "score": conf, "cap_visible": True, "label_box": None,
                                "yolo": True, "reader_agrees": bool(agree)})
        return bottles, []


class Tracker:
    """Association over frames + majority vote on the number so one bad OCR read cannot cause a pick."""

    def __init__(self, vote_window=7, vote_min=3):
        self.tracks = {}
        self.next_id = 1
        self.window, self.vote_min = vote_window, vote_min

    def update(self, dets, kind, now):
        for t in list(self.tracks.values()):
            if t["kind"] == kind and now - t["last"] > 1.5:
                del self.tracks[t["id"]]
        assigned = set()
        for d in sorted(dets, key=lambda d: -d["score"]):
            cx = (d["box"][0] + d["box"][2]) / 2
            cy = (d["box"][1] + d["box"][3]) / 2
            size = max(d["box"][2] - d["box"][0], d["box"][3] - d["box"][1], 1)
            best, bd = None, 1e9
            for t in self.tracks.values():
                if t["kind"] != kind or t["id"] in assigned:
                    continue
                dist = math.hypot(t["cx"] - cx, t["cy"] - cy)
                if dist < 0.9 * max(size, t["size"]) and dist < bd:
                    best, bd = t, dist
            if best is None:
                best = {"id": self.next_id, "kind": kind, "votes": deque(maxlen=self.window), "hits": 0}
                self.tracks[self.next_id] = best
                self.next_id += 1
            assigned.add(best["id"])
            best.update(cx=cx, cy=cy, size=size, last=now)
            best["hits"] += 1
            if d.get("number") is not None:
                if kind == "marker" and best["votes"]:
                    # printed cards read cleanly: when the card under a track now reads a different number, it is a
                    # different card (neighbours swap places while the robot turns) - drop the old votes
                    top = Counter(n for n, _ in best["votes"]).most_common(1)[0][0]
                    if top != d["number"] and d.get("number_conf", 0.0) >= 0.5:
                        best["votes"].clear()
                best["votes"].append((d["number"], d.get("number_conf", 0.0)))
            d["id"] = best["id"]
            d["hits"] = best["hits"]
            if best["votes"]:
                cnt = Counter(n for n, _ in best["votes"])
                num, c = cnt.most_common(1)[0]
                n_votes = len(best["votes"])
                stable = None
                if n_votes == 1:
                    stable = num if best["votes"][0][1] >= 0.8 else None   # a single very confident read
                elif c >= 2 and c >= min(self.vote_min, n_votes):
                    stable = num
                d["stable_number"] = stable
                d["vote_share"] = round(c / n_votes, 2)
            else:
                d["stable_number"] = None
                d["vote_share"] = 0.0
        return dets


class VisionSystem:
    def __init__(self, cfg):
        self.cfg = cfg
        v = cfg["vision"]
        if v.get("threads"):
            cv2.setNumThreads(int(v["threads"]))
        self._reader = None
        self._classical = None
        self.expect_fn: Callable[[], Any] = lambda: None  # set by the app: "bottle" or "slot" (what the robot looks for)
        self.slot_seen = {}                    # slot number -> time it was last seen as a card
        self.slot_memory_s = 4.0
        self.f_px = (cfg["camera"]["width"] / 2) / math.tan(math.radians(cfg["camera"]["hfov_deg"]) / 2)
        self.workbench: Any = None             # WorkbenchOverlay (set by the app): slot markers in vial mode
        self.vial = None
        self.vial_backend_role = None
        self.vial_backup_ready = False
        if v.get("detector") == "vial":
            import json as _json
            vm_primary = resolve(cfg, v.get("vial_model", "output/models/vial_detector.onnx"))
            vm_backup_rel = v.get("vial_backup_model", "output/models/vial_detector_ssd.onnx")
            vm_backup = resolve(cfg, vm_backup_rel) if vm_backup_rel else None
            self.vial_backup_ready = bool(vm_backup is not None and vm_backup.exists())
            wb_path = resolve(cfg, (cfg.get("workbench") or {}).get("map_path", "data/workbench_map.json"))
            vids = _json.loads(wb_path.read_text(encoding="utf-8")).get("valid_ids") if wb_path.exists() else None
            if vids:                             # (None = no check at all)
                vids = sorted(set(map(int, vids)) | set(map(int, v.get("extra_vial_numbers", []))))
            min_conf = float(v.get("hand_min_conf", 0.55))

            cnn_reader = None
            pm_rel = v.get("printed_digit_model")
            if pm_rel:
                pm = resolve(cfg, pm_rel)
                if not pm.exists() and pm.suffix.lower() == ".onnx":
                    alt = pm.with_suffix(".npz")
                    if alt.exists():
                        pm = alt
                if pm.exists():
                    cnn_reader = PrintedDigitReader(pm, valid_ids=vids, min_conf=min_conf)

            crnn_reader = None
            sm_rel = v.get("seq_ocr_model", "output/models/label_crnn.onnx")
            if sm_rel:
                sm = resolve(cfg, sm_rel)
                if sm.exists():
                    crnn_reader = SeqLabelOCR(sm, valid_ids=vids, min_conf=float(v.get("seq_ocr_min_conf", 0.50)))

            ocr_mode = str(v.get("ocr_backend", "ensemble")).strip().lower()
            reader = CompositeDigitReader(crnn_reader, cnn_reader, mode=ocr_mode) if (crnn_reader or cnn_reader) else None

            embedder = None
            if v.get("vial_embedder_enabled", True):
                em_path = resolve(cfg, v.get("vial_embedder_model", "output/models/vial_embedder.onnx"))
                eb_path = resolve(cfg, v.get("vial_embedder_bank", "output/models/vial_embeddings.npz"))
                if em_path.exists() and eb_path.exists():
                    try:
                        cand_emb = VialEmbedVerifier(em_path, eb_path)
                        if cand_emb.ready:
                            embedder = cand_emb
                    except Exception as exc:
                        print(f"[vision] embedder unavailable ({exc}); continuing without embedding check")

            use_backup = bool(v.get("vial_use_backup", False))
            candidates: list[tuple[str, Path]] = []
            if use_backup and vm_backup is not None:
                candidates.append(("backup", vm_backup))
            candidates.append(("primary", vm_primary))
            if not use_backup and vm_backup is not None and vm_backup != vm_primary:
                candidates.append(("backup", vm_backup))

            errors: list[str] = []
            for role, cand_path in candidates:
                if not cand_path.exists():
                    errors.append(f"{role}:{cand_path} missing")
                    continue
                try:
                    backend = load_box_backend(
                        cand_path,
                        int(v.get("yolo_imgsz", 640)),
                        float(v.get("confidence_threshold", 0.35)),
                    )
                    self.vial = TrackedVialDetector(backend, reader, v, self.f_px, embedder=embedder)
                    self.vial_backend_role = role
                    backup_note = "active" if role == "backup" else ("armed" if self.vial_backup_ready else "none")
                    print(
                        f"[vision] hardware ready ({role}): Stage 1 {getattr(backend, 'version', cand_path.name)} "
                        f"({getattr(backend, 'imgsz', v.get('yolo_imgsz', 640))}px, classes={getattr(backend, 'names', [])}) "
                        f"| Backup {backup_note} "
                        f"| Embedder {'MobileNetV2-ONNX' if embedder and embedder.ready else 'disabled'} "
                        f"| Stage 2 {reader.backend_name if reader and reader.ready else 'disabled'}"
                    )
                    break
                except Exception as exc:
                    errors.append(f"{role}:{cand_path.name} ({exc})")

            if self.vial is None:
                detail = "; ".join(errors) if errors else "no candidates configured"
                print(f"[vision] vial detector unavailable ({detail}); no fallback models loaded")
        self.hand = None
        if self.vial is None and v.get("detector", "handwritten") in ("handwritten", "yolo"):
            mp = resolve(cfg, v.get("hand_model", "output/models/hand_digits.npz"))
            yolo = None
            if v.get("detector") == "yolo":
                yp = resolve(cfg, v.get("yolo_model", "output/models/labels_yolo.pt"))
                try:
                    yolo = YoloCandidates(yp, float(v.get("confidence_threshold", 0.35)))
                except Exception as exc:
                    print(f"[vision] YOLO model unavailable ({exc}); using the ink detector")
            if mp.exists():
                self.hand = TrackedHandwrittenDetector(HandDigitReader(mp), v, self.f_px, yolo)
            else:
                print(f"[vision] {mp} not found - run tools/train_handwritten.py; using the classical detector")
        self.yolo = None
        if v.get("detector") != "vial" and self.vial is None and self.hand is None:
            mp = resolve(cfg, v["detector_model"])
            if YOLO is not None and mp.exists():
                try:
                    self.yolo = YoloDetector(mp, float(v["confidence_threshold"]), self.reader)
                except Exception as exc:                 # pragma: no cover
                    print(f"[vision] YOLO model failed to load ({exc}); using classical detector.")
        self.bottle_tracker = Tracker(v["number_vote_window"], v["number_vote_min"])
        self.marker_tracker = Tracker(v["number_vote_window"], v["number_vote_min"])
        self.frame_counter = 0

    @property
    def reader(self):
        if self._reader is None:
            v = self.cfg["vision"]
            self._reader = DigitReader(resolve(self.cfg, v["digit_model"]), v["label_min"], v["label_max"],
                                       v.get("use_tesseract_fallback", True))
        return self._reader

    @property
    def classical(self):
        if self._classical is None:
            v = self.cfg["vision"]
            self._classical = ClassicalDetector(self.reader, v["label_min"], v["label_max"], v.get("slot_card_hsv"))
        return self._classical

    def reset_tracking(self):
        """Forget all tracks (use between unrelated images)."""
        self.bottle_tracker.tracks.clear()
        self.marker_tracker.tracks.clear()
        self.slot_seen.clear()
        if self.hand is not None:
            self.hand.reset()
        if self.vial is not None:
            self.vial.reset()

    def inspect(self, frame):
        H, W = frame.shape[:2]
        now = time.time()
        f_px = (W / 2) / math.tan(math.radians(self.cfg["camera"]["hfov_deg"]) / 2)
        try:
            expect = self.expect_fn()
        except Exception:
            expect = None
        recent = {n for n, t in self.slot_seen.items() if now - t <= self.slot_memory_s}
        oods = []
        if self.cfg["vision"].get("detector") == "vial":
            if self.vial is not None:
                bottles, markers, oods = self.vial.observe(frame)
            else:
                bottles, markers, oods = [], [], []
            if not markers and self.workbench is not None:
                # the vial detector only finds vials: the slots are the workbench spots, located by
                # registering the 123-node map onto this frame (sticker homography)
                try:
                    self.workbench.refine(frame)
                    p2w = getattr(self.vial, "p2w", None) if self.vial is not None else None
                    markers = self.workbench.slot_markers(W, H, float(self.cfg["vision"]["marker_width_cm"]), p2w)
                except Exception as exc:
                    print(f"[vision] workbench slot markers failed: {exc!r}")
                    markers = []
        elif self.vial is not None:
            bottles, markers, oods = self.vial.observe(frame)
        elif self.hand is not None:
            bottles, markers = self.hand.observe(frame)        # ByteTrack IDs + numbers read once per track
        else:
            bottles, markers = self.classical.detect(frame, expect, recent)
        for m in markers:
            if m.get("number") is not None:
                self.slot_seen[m["number"]] = now
        if self.cfg["vision"].get("detector") != "vial" and self.yolo is not None and self.hand is None and self.vial is None:
            yb, _ = self.yolo.detect(frame)
            # YOLO boxes take priority; keep classical ones that YOLO missed
            merged = list(yb)
            for b in bottles:
                if all(iou(b["box"], y["box"]) < 0.3 for y in yb):
                    merged.append(b)
            bottles = merged
        if self.cfg["vision"].get("detector") != "vial" and self.hand is None and self.vial is None:
            self.bottle_tracker.update(bottles, "bottle", now)
            self.marker_tracker.update(markers, "marker", now)
        v = self.cfg["vision"]
        for b in bottles:
            self._geometry(b, W, H, f_px, v["bottle_height_cm"], b.get("full_height_px", b["box"][3] - b["box"][1]))
        for m in markers:
            self._geometry(m, W, H, f_px, v["marker_width_cm"], m["box"][2] - m["box"][0])
        self.frame_counter += 1
        det_name = (
            "vial"
            if self.vial
            else (
                "vial (unavailable)"
                if v.get("detector") == "vial"
                else ("handwritten" if self.hand else ("yolo+classical" if self.yolo else "classical"))
            )
        )
        return {"timestamp": now, "frame_w": W, "frame_h": H, "frame_id": self.frame_counter,
                "bottles": bottles, "markers": markers, "ood": oods, "detector": det_name}

    @staticmethod
    def _geometry(d, W, H, f_px, real_cm, size_px):
        x1, y1, x2, y2 = d["box"]
        cx = (x1 + x2) / 2
        d["cx"], d["cy"] = round(cx, 1), round((y1 + y2) / 2, 1)
        d["bearing_deg"] = round(math.degrees(math.atan2(cx - W / 2, f_px)), 2)
        if d.get("range_cm_est") is None:                 # the handwritten detector measures it itself
            d["range_cm_est"] = round(f_px * real_cm / max(size_px, 1.0), 1)


def annotate(frame, obs, extra_text=None):
    """Draw detections on a copy of the frame (for the local window and the web stream)."""
    img = frame.copy()
    for b in obs.get("bottles", []):
        x1, y1, x2, y2 = b["box"]
        num = b.get("stable_number") or b.get("number")
        col = (0, 200, 0) if num else (0, 165, 255)
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
        tid = f"#{b['id']} " if b.get("id") is not None else ""
        txt = f"{tid}bottle {num if num else '?'}  {b.get('range_cm_est', 0):.0f}cm"
        cv2.putText(img, txt, (x1, max(14, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    for m in obs.get("markers", []):
        if m.get("source") == "workbench":
            continue                                         # drawn by the workbench blueprint overlay instead
        x1, y1, x2, y2 = m["box"]
        cv2.rectangle(img, (x1, y1), (x2, y2), (255, 120, 0), 2)
        tid = f"#{m['id']} " if m.get("id") is not None else ""
        cv2.putText(img, f"{tid}slot {m.get('stable_number') or m.get('number') or '?'}", (x1, max(14, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 120, 0), 1, cv2.LINE_AA)
    for o in obs.get("ood", []):
        x1, y1, x2, y2 = o["box"]
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 2)
        cv2.putText(img, f"OOD (ignore) {o.get('score', 0):.2f}", (x1, max(14, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 255), 1, cv2.LINE_AA)
    if extra_text:
        cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
        cv2.putText(img, extra_text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


class CameraSource:
    """Webcam index, video file, or 'images:<folder>' (plays still frames; for tests/demos)."""

    def __init__(self, cfg, cam_cfg=None):
        c = cam_cfg or cfg["camera"]
        src = c["source"]
        self.images = None
        self.i = 0
        if isinstance(src, str) and src.startswith("images:"):
            folder = resolve(cfg, src.split(":", 1)[1])
            self.images = sorted(p for p in Path(folder).glob("*") if p.suffix.lower() in (".jpg", ".png"))
            if not self.images:
                raise RuntimeError(f"No images in {folder}")
            self.cap = None
        else:
            self.cap = self._open(src)
            self._latest = None
            if isinstance(src, str) and src.startswith(("http://", "https://")):
                # network streams (Webots bridge, IP cameras) buffer every frame while nobody reads them: a reader
                # thread keeps only the newest, so a camera switched in later never serves seconds-old frames
                self._latest = {"frame": None, "n": 0, "served": 0, "cond": threading.Condition(), "run": True}
                threading.Thread(target=self._pump, daemon=True, name="camera-pump").start()
                return
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(c["width"]))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(c["height"]))
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # USB webcams give 640x480 at 30 fps only as MJPG; raw YUYV over USB often drops to 10 fps
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            if not self.cap.isOpened():
                raise RuntimeError("Camera could not be opened. Check camera.source and /dev/video*.")

    @staticmethod
    def _open(src):
        """Index, file/URL, or a device path such as the udev symlink /dev/cam-front (resolved to /dev/videoN
        and opened with the V4L2 backend, so the camera keeps its role whatever number the kernel gave it)."""
        if str(src).isdigit():
            return cv2.VideoCapture(int(src))
        s = str(src)
        if s.startswith("/dev/"):
            import os
            import re
            real = os.path.realpath(s)
            m = re.fullmatch(r"/dev/video(\d+)", real)
            if m:
                return cv2.VideoCapture(int(m.group(1)), cv2.CAP_V4L2)
        return cv2.VideoCapture(s)

    def _pump(self):
        L = self._latest
        while L["run"]:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with L["cond"]:
                L["frame"], L["n"] = frame, L["n"] + 1
                L["cond"].notify_all()

    def read(self):
        if self.images is not None:
            img = cv2.imread(str(self.images[self.i % len(self.images)]))
            self.i += 1
            return img is not None, img
        if self._latest is not None:
            L = self._latest
            with L["cond"]:
                L["cond"].wait_for(lambda: L["n"] > L["served"], timeout=2.0)
                if L["frame"] is None:
                    return False, None
                L["served"] = L["n"]
                return True, L["frame"].copy()
        return self.cap.read()

    def release(self):
        if getattr(self, "_latest", None) is not None:
            self._latest["run"] = False
        if self.cap is not None:
            self.cap.release()


class CameraManager:
    """State-gated dual-camera manager for Raspberry Pi 5 (front always; wrist in ALIGN/PICK/DROP/VERIFY).

    Only ONE stream is read at a time to preserve USB bandwidth and CPU headroom.
    When `cameras.wrist.enabled` is False, all requests seamlessly use `front`.
    """

    def __init__(self, cfg, source_factory=None):
        factory = source_factory or CameraSource
        cams = cfg.get("cameras") or {}
        front_cfg = dict(cfg.get("camera", {}))
        if "front" in cams:
            # Explicit top-level `camera.source` overrides (e.g. --camera CLI flag) win over cameras.front
            merged = dict(cams["front"])
            if front_cfg.get("source") not in (None, 0) or "front" not in cams:
                merged["source"] = front_cfg.get("source", merged.get("source", 0))
            front_cfg = merged
        self._lock = threading.Lock()
        self.sources = {"front": factory(cfg, front_cfg)}
        wrist_cfg = cams.get("wrist") or {}
        if wrist_cfg.get("enabled"):
            try:
                self.sources["wrist"] = factory(cfg, wrist_cfg)
            except Exception as exc:
                print(f"[camera] wrist camera unavailable ({exc}); using front only")
        self.active_name = "front"

    def set_active(self, name: str) -> str:
        with self._lock:
            target = name if name in self.sources else "front"
            if target != self.active_name:
                self.active_name = target
                cam = self.sources[target]
                for _ in range(2):
                    cam.read()
            return self.active_name

    def read(self):
        with self._lock:
            self.last_read_name = self.active_name          # which camera this frame came from
            return self.sources[self.active_name].read()

    def release(self):
        with self._lock:
            for cam in self.sources.values():
                try:
                    cam.release()
                except Exception:
                    pass


class VisionWorker:
    """Background thread: camera -> VisionSystem -> latest observation (+ annotated JPEG for the web page)."""

    def __init__(self, cfg, camera, vision, max_fps=15):
        self.camera, self.vision = camera, vision
        self.cond = threading.Condition()
        self.obs = None
        self.frame = None
        self._jpeg = None
        self._jpeg_t = 0.0
        self.overlay: Callable[[], str | None] = lambda: None  # callable returning a status string drawn on the stream
        self.post_annotate: Callable[[Any, Any], Any] | None = None  # optional (annotated_img, obs) -> annotated_img
        self.on_obs = []                     # callbacks(obs) after every processed frame (object registry)
        self.stream_period = 1.0 / max(1, cfg["vision"].get("stream_fps", 8))
        self.min_period = 1.0 / max_fps
        self.fps = 0.0
        self.running = True
        self.errors = 0
        self._thread = threading.Thread(target=self._loop, daemon=True, name="vision")
        self._thread.start()

    def _loop(self):
        last = time.time()
        while self.running:
            t0 = time.time()
            try:
                ok, frame = self.camera.read()
                if not ok or frame is None:
                    self.errors += 1
                    time.sleep(0.1)
                    continue
                obs = self.vision.inspect(frame)
                obs["camera"] = getattr(self.camera, "last_read_name", "front")
            except Exception as exc:                         # never let a bad frame kill the thread
                self.errors += 1
                print(f"[vision] frame error: {exc!r}")
                time.sleep(0.1)
                continue
            self.frame = frame                   # observers (click targeting) need this frame
            for cb in self.on_obs:               # run BEFORE publishing, so the mission sees their additions
                try:
                    cb(obs)
                except Exception as exc:
                    print(f"[vision] observer error: {exc!r}")
            with self.cond:
                self.obs, self.frame = obs, frame
                self.cond.notify_all()
            now = time.time()
            if now - self._jpeg_t >= self.stream_period:
                img = annotate(frame, self._visible(obs), self.overlay())
                if self.post_annotate is not None:
                    try:
                        img = self.post_annotate(img, obs)
                    except Exception as exc:
                        print(f"[vision] post_annotate error: {exc!r}")
                ok2, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 65])
                if ok2:
                    self._jpeg, self._jpeg_t = buf.tobytes(), now
            self.fps = 0.9 * self.fps + 0.1 / max(now - last, 1e-3)
            last = now
            time.sleep(max(0.0, self.min_period - (time.time() - t0)))

    @staticmethod
    def _visible(obs):
        """Hide one-frame cap-only blips from the stream."""
        o = dict(obs)
        o["bottles"] = [b for b in obs["bottles"] if b.get("number") is not None or b.get("hits", 0) >= 4]
        return o

    def latest(self):
        return self.obs

    def wait_newer(self, t, timeout=1.0):
        end = time.time() + timeout
        with self.cond:
            while self.obs is None or self.obs["timestamp"] <= t:
                left = end - time.time()
                if left <= 0:
                    return None
                self.cond.wait(left)
            return self.obs

    def jpeg(self):
        return self._jpeg

    def stop(self, timeout=3.0):
        """Stop and wait for the thread: Python aborts if it exits while the thread is still inside OpenCV."""
        self.running = False
        if self._thread is not threading.current_thread():
            self._thread.join(timeout)
