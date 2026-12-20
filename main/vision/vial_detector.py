"""Backend-agnostic Stage 1 + ByteTrack + Stage 2 printed-label detector for Raspberry Pi 5.

Decouples detection from Roboflow or PyTorch lock-in:
  * `OnnxBoxBackend`        - pure OpenCV DNN (`cv2.dnn.readNetFromONNX`), zero PyTorch/ultralytics needed
  * `UltralyticsBoxBackend` - loads NCNN directories (`*_ncnn_model/`) or `.pt` weights if `ultralytics` exists
  * Any custom callable     - `(frame) -> [{"kind": "vial"|"ood", "box": [x1,y1,x2,y2], "score": float}, ...]`

OOD detections (`DOD`, `ood`, `inhaler`, `lip balm`) are returned separately so they can be shown in red
on the dashboard overlay without ever entering bottle tracking or triggering a pick.
"""
import json
import math
import re
from pathlib import Path

import cv2
import numpy as np

from .bytetrack import ByteTracker


def classify_label(name: str) -> str | None:
    """Map model class label -> 'vial' | 'ood' | None."""
    low = str(name).strip().lower()
    if low in ("dod", "ood", "distractor"):
        return "ood"
    if low.startswith("sample") or "vial" in low or "bottle" in low:
        return "vial"
    return None


def parse_vial_number(name: str) -> int | None:
    """Extract vial integer number from a class name (e.g. 'Sample1' -> 1) when it is a vial."""
    if classify_label(name) != "vial":
        return None
    m = re.search(r"(\d+)$", str(name).strip())
    return int(m.group(1)) if m else None


def _letterbox(frame: np.ndarray, size: int) -> tuple[np.ndarray, float, int, int]:
    H, W = frame.shape[:2]
    scale = min(size / float(W), size / float(H))
    nw, nh = int(round(W * scale)), int(round(H * scale))
    resized = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas[py:py + nh, px:px + nw] = resized
    return canvas, scale, px, py


class OnnxBoxBackend:
    """Pure OpenCV DNN YOLO-style ONNX detector (no PyTorch/onnxruntime required on Pi 5)."""

    def __init__(self, model_path, imgsz: int = 640, conf: float = 0.35, iou: float = 0.45, names=None):
        self.model_path = str(model_path)
        self.net = cv2.dnn.readNetFromONNX(self.model_path)
        resolved_imgsz = int(imgsz)
        resolved_names = names
        resolved_version = Path(model_path).stem
        meta_path = Path(model_path).with_suffix(".json")
        if meta_path.is_file():
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                if resolved_names is None and isinstance(meta.get("names"), list) and meta["names"]:
                    resolved_names = [str(x) for x in meta["names"]]
                if isinstance(meta.get("imgsz"), int) and int(meta["imgsz"]) > 0:
                    resolved_imgsz = int(meta["imgsz"])
                if meta.get("version"):
                    resolved_version = str(meta["version"])
            except Exception:
                pass
        self.imgsz = resolved_imgsz
        self.conf = float(conf)
        self.iou = float(iou)
        self.names = list(resolved_names or ["vial", "ood"])
        self.version = resolved_version

    def predict(self, frame: np.ndarray) -> list[dict]:
        H, W = frame.shape[:2]
        padded, scale, pad_x, pad_y = _letterbox(frame, self.imgsz)
        blob = cv2.dnn.blobFromImage(padded, 1.0 / 255.0, (self.imgsz, self.imgsz), swapRB=True, crop=False)
        self.net.setInput(blob)
        raw = self.net.forward()
        arr = np.asarray(raw)
        if arr.ndim == 3:
            arr = arr[0]

        # Layout A: end-to-end (N, 6) = [x1, y1, x2, y2, score, cls]
        if arr.ndim == 2 and arr.shape[1] == 6:
            cands = []
            for x1, y1, x2, y2, score, cls in arr:
                if float(score) < self.conf:
                    continue
                cname = self.names[int(cls)] if int(cls) < len(self.names) else str(int(cls))
                kind = classify_label(cname)
                if kind is None:
                    continue
                bx1 = int(max(0, min(W - 1, (x1 - pad_x) / scale)))
                by1 = int(max(0, min(H - 1, (y1 - pad_y) / scale)))
                bx2 = int(max(0, min(W, (x2 - pad_x) / scale)))
                by2 = int(max(0, min(H, (y2 - pad_y) / scale)))
                if bx2 - bx1 >= 6 and by2 - by1 >= 6:
                    cands.append({
                        "kind": kind,
                        "label": cname,
                        "number": parse_vial_number(cname),
                        "box": [bx1, by1, bx2, by2],
                        "score": round(float(score), 3),
                    })
            # Suppress overlapping duplicate boxes via class-agnostic greedy NMS
            cands.sort(key=lambda d: d["score"], reverse=True)
            out = []
            for cand in cands:
                ax1, ay1, ax2, ay2 = cand["box"]
                a_area = max(1, (ax2 - ax1) * (ay2 - ay1))
                dup = False
                for kept in out:
                    kx1, ky1, kx2, ky2 = kept["box"]
                    ix1, iy1 = max(ax1, kx1), max(ay1, ky1)
                    ix2, iy2 = min(ax2, kx2), min(ay2, ky2)
                    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
                    if inter > 0:
                        union = a_area + max(1, (kx2 - kx1) * (ky2 - ky1)) - inter
                        if inter / float(union) > self.iou:
                            dup = True
                            break
                if not dup:
                    out.append(cand)
            return out

        # Layout B: standard (4+C, N) -> transpose to (N, 4+C)
        if arr.shape[0] < arr.shape[1] and arr.shape[0] <= 64:
            arr = arr.T
        if arr.shape[1] < 5:
            return []

        scores_mat = arr[:, 4:]
        cls_ids = np.argmax(scores_mat, axis=1)
        confs = scores_mat[np.arange(len(arr)), cls_ids]
        keep = confs >= self.conf
        if not np.any(keep):
            return []

        boxes_xywh = arr[keep, :4]
        confs = confs[keep]
        cls_ids = cls_ids[keep]

        rects, scores, kinds, labels, numbers = [], [], [], [], []
        for (xc, yc, bw, bh), sc, cid in zip(boxes_xywh, confs, cls_ids):
            cname = self.names[int(cid)] if int(cid) < len(self.names) else str(int(cid))
            kind = classify_label(cname)
            if kind is None:
                continue
            x1 = (xc - bw / 2.0 - pad_x) / scale
            y1 = (yc - bh / 2.0 - pad_y) / scale
            w_orig = bw / scale
            h_orig = bh / scale
            rects.append([int(round(x1)), int(round(y1)), int(round(w_orig)), int(round(h_orig))])
            scores.append(float(sc))
            kinds.append(kind)
            labels.append(cname)
            numbers.append(parse_vial_number(cname))

        if not rects:
            return []
        idxs = cv2.dnn.NMSBoxes(rects, scores, self.conf, self.iou)
        out = []
        for idx in np.asarray(idxs).ravel():
            rx, ry, rw, rh = rects[int(idx)]
            bx1, by1 = max(0, rx), max(0, ry)
            bx2, by2 = min(W, rx + rw), min(H, ry + rh)
            if bx2 - bx1 >= 6 and by2 - by1 >= 6:
                out.append({
                    "kind": kinds[int(idx)],
                    "label": labels[int(idx)],
                    "number": numbers[int(idx)],
                    "box": [bx1, by1, bx2, by2],
                    "score": round(scores[int(idx)], 3),
                })
        return out


class UltralyticsBoxBackend:
    """NCNN or PyTorch Ultralytics detector backend."""

    def __init__(self, model_path, imgsz: int = 416, conf: float = 0.35):
        from ultralytics import YOLO
        self.model = YOLO(str(model_path), task="detect")
        self.imgsz = int(imgsz)
        self.conf = float(conf)

    def predict(self, frame: np.ndarray) -> list[dict]:
        H, W = frame.shape[:2]
        out = []
        for pred in self.model.predict(source=frame, imgsz=self.imgsz, conf=self.conf, verbose=False):
            for b in pred.boxes or []:
                name = str(pred.names.get(int(b.cls[0].item()), ""))
                kind = classify_label(name)
                if kind is None:
                    continue
                x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
                x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
                if x2 - x1 >= 6 and by_ok(y1, y2):
                    out.append({
                        "kind": kind,
                        "label": name,
                        "number": parse_vial_number(name),
                        "box": [x1, y1, x2, y2],
                        "score": round(float(b.conf[0].item()), 3),
                    })
        return out


def by_ok(y1: int, y2: int) -> bool:
    return (y2 - y1) >= 6


def load_box_backend(model_path: str | Path, imgsz: int = 416, conf: float = 0.35):
    p = Path(model_path)
    if not p.exists():
        raise FileNotFoundError(p)
    if p.suffix.lower() == ".onnx":
        return OnnxBoxBackend(p, imgsz=imgsz, conf=conf)
    return UltralyticsBoxBackend(p, imgsz=imgsz, conf=conf)


class TrackedVialDetector:
    """Stage 1 (`vial` vs `ood`) + ByteTrack + read-once `PrintedDigitReader`."""

    def __init__(self, backend, reader, vcfg: dict, f_px: float, p2w=None, embedder=None):
        self.backend = backend
        self.reader = reader
        self.embedder = embedder
        self.v = vcfg
        self.f_px = float(f_px)
        self.p2w = p2w
        self.tracker = ByteTracker("bottle")
        self.vote_min = int(vcfg.get("number_vote_min", 3))
        self.vote_window = int(vcfg.get("number_vote_window", 7))
        self.audit_every = int(vcfg.get("number_audit_every", 10))
        self.min_conf = float(vcfg.get("hand_min_conf", 0.55))
        self.reads = 0

    def reset(self) -> None:
        self.tracker.reset()

    def ground_range(self, box):
        """Camera-to-vial distance (cm) from the floor point under the box (p2w homography), else None."""
        if self.p2w is None or getattr(self.p2w, "H", None) is None:
            return None
        try:
            wx, wy = self.p2w.map((box[0] + box[2]) / 2.0, float(box[3]))
        except Exception:
            return None
        return math.hypot(wx, wy) if wy > 0 else None

    def readable(self, box, ground_cm=None) -> bool:
        """True when the label digits in this vial box are at least vision.min_digit_px tall (digit height scaled
        from the box by bottle_digit_cm / bottle_height_cm). Farther vials are tracked but their number is not
        voted on: in Webots, reads beyond ~60 cm were wrong at 0.6-0.86 confidence.

        With a floor distance (`ground_cm`), a box much taller than one vial at that distance is not readable
        either: it is a near vial and the one behind it in a single box (a single vial measured 1.25-1.3x the
        bottle_height_cm size in Webots, merged boxes 1.8-2.9x), and its label read was the wrong vial's."""
        h = float(box[3] - box[1])
        bottle_cm = float(self.v.get("bottle_height_cm", 6.0))
        digit = h * float(self.v.get("bottle_digit_cm", 0.9)) / bottle_cm
        if digit < float(self.v.get("min_digit_px", 12)):
            return False
        if ground_cm:
            expected = self.f_px * bottle_cm / float(ground_cm)
            if h > float(self.v.get("max_box_height_ratio", 1.55)) * expected:
                return False
        return True

    def _read_track(self, track, frame: np.ndarray, box: list[int],
                    det_number: int | None = None, det_conf: float = 0.0, readable: bool = True) -> None:
        if det_number is not None:
            n, conf = int(det_number), float(det_conf)
            min_conf = 0.0
        else:
            x1, y1, x2, y2 = box
            crop = frame[y1:y2, x1:x2]
            if crop.size == 0 or self.reader is None or not self.reader.ready:
                return
            if not readable:
                return                                   # digits too small (or two vials in one box): no vote
            if track.number is not None and (self.audit_every <= 0 or track.hits % self.audit_every):
                return
            self.reads += 1
            n, conf = self.reader.read_vial(crop)
            min_conf = self.min_conf

        if track.number is not None:
            if self.audit_every <= 0 or track.hits % self.audit_every:
                return
            if n is None or conf < min_conf:
                return
            track.audits = (track.audits + [n])[-3:]
            if len(track.audits) == 3 and all(x != track.number for x in track.audits):
                track.number, track.votes, track.audits = None, [], []
            return

        if len(track.votes) >= self.vote_window:
            track.votes = track.votes[-(self.vote_window - 1):]
        if n is None or conf < min_conf:
            track.not_digit += 1
            return
        track.votes.append((n, conf))
        counts: dict[int, int] = {}
        for v, _ in track.votes:
            counts[v] = counts.get(v, 0) + 1
        best, cnt = max(counts.items(), key=lambda kv: kv[1])
        if cnt >= self.vote_min and cnt / len(track.votes) >= 0.6:
            track.number = best

    def observe(self, frame: np.ndarray) -> tuple[list[dict], list[dict], list[dict]]:
        H, W = frame.shape[:2]
        preds = self.backend(frame) if callable(self.backend) else self.backend.predict(frame)
        raw_vials = [p for p in preds if p.get("kind") == "vial"]
        oods = [p for p in preds if p.get("kind") == "ood"]

        vials = []
        if self.embedder is not None and getattr(self.embedder, "ready", False):
            for det in raw_vials:
                bx1, by1, bx2, by2 = [int(x) for x in det["box"]]
                bx1, by1 = max(0, bx1), max(0, by1)
                bx2, by2 = min(W, bx2), min(H, by2)
                crop = frame[by1:by2, bx1:bx2]
                if crop.size == 0:
                    continue
                res = self.embedder.verify(crop)
                if not res["is_vial"]:
                    demoted = dict(det)
                    demoted["kind"] = "ood"
                    demoted["ood_source"] = "embedder"
                    demoted["vial_sim"] = res["vial_sim"]
                    demoted["ood_sim"] = res["ood_sim"]
                    oods.append(demoted)
                else:
                    accepted = dict(det)
                    accepted["vial_sim"] = res["vial_sim"]
                    vials.append(accepted)
        else:
            vials = raw_vials

        bottles = []
        bottle_h_cm = float(self.v.get("bottle_height_cm", 6.0))
        for track, det in self.tracker.update(vials):
            box = det["box"]
            ground = self.ground_range(box)
            ok_read = self.readable(box, ground)
            prev = getattr(track, "ground_cm", None)
            if ground is not None and prev is not None and abs(ground - prev) > max(10.0, 0.4 * min(ground, prev)):
                # the box under this track is now a different vial: driving up to a vial pushes it out of the
                # bottom of the frame and the tracker hands its ID (and number) to the vial behind it. In
                # Webots this labelled vial 6 as "2" at 35 cm while vial 2 itself was 11 cm away.
                track.number, track.votes, track.audits = None, [], []
            track.ground_cm = ground
            self._read_track(
                track,
                frame,
                box,
                det_number=det.get("number"),
                det_conf=float(det.get("score", 0.0)),
                readable=ok_read,
            )
            last = track.votes[-1] if track.votes else (None, 0.0)
            share = (sum(1 for v, _ in track.votes if v == track.number) / len(track.votes)) if track.votes else 0.0
            conf = last[1] if track.number is None else max(c for v, c in track.votes if v == track.number)
            rng = ground if ground is not None else self.f_px * bottle_h_cm / max(box[3] - box[1], 1)

            bottles.append({
                "id": track.id,
                "hits": track.hits,
                "box": list(box),
                "full_height_px": float(box[3] - box[1]),
                "number": track.number or last[0],
                "stable_number": track.number,
                "number_conf": conf,
                "vote_share": round(share, 2),
                "score": det["score"],
                "cap_visible": True,
                "label_box": None,
                "range_cm_est": round(float(rng), 1),
                "readable": ok_read,                # label big enough to vote on its number
            })
        return bottles, [], oods
