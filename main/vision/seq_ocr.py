"""Segmentation-free Stage 2 sequence OCR alternative (Conv-CTC ONNX) & ensemble wrapper.

Reads entire 1-3 digit vial/spot labels directly from grayscale crops via pure OpenCV DNN
without Otsu thresholding or connected-component splitting, handling touching digits and glare.
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from .printed_digits import extract_label_crop

CTC_CHARS = ["<blank>"] + [str(d) for d in range(10)]


def preprocess_seq_label(label_bgr: np.ndarray, img_h: int = 32, img_w: int = 96) -> np.ndarray | None:
    """Convert a BGR/gray label crop into a normalised (1, 1, img_h, img_w) float32 tensor."""
    if label_bgr is None or label_bgr.size == 0:
        return None
    g = cv2.cvtColor(label_bgr, cv2.COLOR_BGR2GRAY) if label_bgr.ndim == 3 else label_bgr
    h, w = g.shape[:2]
    if h < 8 or w < 6:
        return None

    gf = g.astype(np.float32)
    p2, p98 = np.percentile(gf, (2.0, 98.0))
    if p98 - p2 >= 25.0:
        gf = np.clip((gf - p2) * (255.0 / (p98 - p2)), 0.0, 255.0)
    fill_val = float(np.percentile(gf, 80.0))

    scale = img_h / float(h)
    nw = max(4, min(img_w, int(round(w * scale))))
    interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_CUBIC
    resized = cv2.resize(gf, (nw, img_h), interpolation=interp)

    canvas = np.full((img_h, img_w), fill_val, dtype=np.float32)
    px = (img_w - nw) // 2
    canvas[:, px:px + nw] = resized
    return (canvas * (1.0 / 255.0))[None, None, :, :].astype(np.float32)


def ctc_greedy_decode(logits_tc: np.ndarray, max_digits: int = 3) -> tuple[str | None, float]:
    """Decode (T, 11) CTC logits -> (digits_str, confidence)."""
    shifted = logits_tc - np.max(logits_tc, axis=1, keepdims=True)
    exps = np.exp(shifted)
    probs = exps / np.sum(exps, axis=1, keepdims=True)
    idxs = np.argmax(probs, axis=1)

    chars: list[str] = []
    confs: list[float] = []
    prev = -1
    for t, idx in enumerate(idxs.tolist()):
        if idx != 0 and idx != prev:
            chars.append(CTC_CHARS[idx])
            confs.append(float(probs[t, idx]))
        prev = idx

    if not chars or len(chars) > max_digits:
        return None, 0.0
    return "".join(chars), float(min(confs))


class SeqLabelOCR:
    """Segmentation-free CRNN-CTC whole-label OCR reader backed by OpenCV DNN ONNX."""

    def __init__(
        self,
        model_path: str | Path,
        valid_ids=None,
        min_conf: float = 0.50,
        img_h: int = 32,
        img_w: int = 96,
    ) -> None:
        self.model_path = str(model_path)
        self.valid_ids = set(int(v) for v in valid_ids) if valid_ids else None
        self.min_conf = float(min_conf)
        self.img_h = int(img_h)
        self.img_w = int(img_w)
        self._net = None
        mp = Path(model_path)
        if mp.is_file():
            self._net = cv2.dnn.readNetFromONNX(str(mp))

    @property
    def ready(self) -> bool:
        return self._net is not None

    def read_label(self, label_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        if not self.ready or label_bgr is None or label_bgr.size == 0:
            return None, 0.0
        blob = preprocess_seq_label(label_bgr, self.img_h, self.img_w)
        if blob is None:
            return None, 0.0
        self._net.setInput(blob)
        raw = np.asarray(self._net.forward(), dtype=np.float32)
        # Expect (1, 11, 1, T) -> squeeze -> (11, T) -> transpose to (T, 11)
        arr = np.squeeze(raw, axis=0)
        if arr.ndim == 3:
            arr = arr[:, 0, :]
        logits_tc = arr.T if arr.shape[0] == len(CTC_CHARS) else arr
        digits_str, conf = ctc_greedy_decode(logits_tc, max_digits=3)
        if digits_str is None or conf < self.min_conf:
            return None, 0.0
        num = int(digits_str)
        if valid_ids is False:
            allowed = None
        elif valid_ids is not None:
            allowed = set(int(v) for v in valid_ids)
        else:
            allowed = self.valid_ids
        if allowed and num not in allowed:
            return None, 0.0
        return num, round(conf, 3)

    def read_vial(self, vial_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        if vial_bgr is None or vial_bgr.size == 0:
            return None, 0.0
        crop = extract_label_crop(vial_bgr)
        num, conf = self.read_label(crop, valid_ids=valid_ids)
        if num is not None:
            return num, conf
        H, W = vial_bgr.shape[:2]
        if H > 1.25 * W:
            for y0f, y1f in ((0.44, 0.78), (0.28, 0.64)):
                sub = vial_bgr[int(H * y0f):int(H * y1f), int(W * 0.16):int(W * 0.84)]
                num, conf = self.read_label(sub, valid_ids=valid_ids)
                if num is not None:
                    return num, conf
        return None, 0.0


class CompositeDigitReader:
    """Configurable Stage 2 OCR facade: 'crnn' | 'cnn' | 'ensemble'."""

    def __init__(self, crnn_reader=None, cnn_reader=None, mode: str = "ensemble") -> None:
        self.crnn = crnn_reader
        self.cnn = cnn_reader
        m = str(mode or "ensemble").strip().lower()
        self.mode = m if m in ("crnn", "cnn", "ensemble") else "ensemble"

    @property
    def ready(self) -> bool:
        return bool((self.crnn and self.crnn.ready) or (self.cnn and self.cnn.ready))

    @property
    def backend_name(self) -> str:
        c1 = bool(self.crnn and self.crnn.ready)
        c2 = bool(self.cnn and self.cnn.ready)
        if self.mode == "crnn" and c1:
            return "crnn-ctc"
        if self.mode == "cnn" and c2:
            return "digit-cnn"
        if c1 and c2:
            return "ensemble(crnn+cnn)"
        if c1:
            return "crnn-ctc"
        if c2:
            return "digit-cnn"
        return "disabled"

    def _run(self, method: str, img: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        crnn_ok = bool(self.crnn and self.crnn.ready)
        cnn_ok = bool(self.cnn and self.cnn.ready)

        if self.mode == "crnn":
            r = self.crnn if crnn_ok else self.cnn
            return getattr(r, method)(img, valid_ids=valid_ids) if r and r.ready else (None, 0.0)
        if self.mode == "cnn":
            r = self.cnn if cnn_ok else self.crnn
            return getattr(r, method)(img, valid_ids=valid_ids) if r and r.ready else (None, 0.0)

        n1, c1 = getattr(self.crnn, method)(img, valid_ids=valid_ids) if crnn_ok else (None, 0.0)
        if n1 is not None and (c1 >= 0.85 or not cnn_ok):
            return n1, c1
        n2, c2 = getattr(self.cnn, method)(img, valid_ids=valid_ids) if cnn_ok else (None, 0.0)
        if n1 is not None and n2 == n1:
            return n1, round(min(0.999, max(c1, c2) + 0.05 * min(c1, c2)), 3)
        if n1 is None:
            return n2, c2
        if n2 is None:
            return n1, c1
        return (n1, c1) if c1 >= c2 else (n2, c2)

    def read_label(self, label_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        return self._run("read_label", label_bgr, valid_ids=valid_ids)

    def read_vial(self, vial_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        return self._run("read_vial", vial_bgr, valid_ids=valid_ids)
