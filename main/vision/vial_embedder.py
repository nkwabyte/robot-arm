"""Few-shot visual embedding verifier for Raspberry Pi 5 (pure OpenCV DNN ONNX + NumPy).

Computes L2-normalised MobileNetV2 embeddings on Stage 1 ``"vial"`` crops and verifies each
crop against a prototype bank built from real vial and DOD crops (rejecting unseen OODs).
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def _letterbox_rgb(crop_bgr: np.ndarray, size: int) -> np.ndarray:
    H, W = crop_bgr.shape[:2]
    scale = min(size / float(W), size / float(H))
    nw, nh = max(1, int(round(W * scale))), max(1, int(round(H * scale)))
    resized = cv2.resize(crop_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
    canvas = np.full((size, size, 3), 128, dtype=np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas[py:py + nh, px:px + nw] = rgb
    return canvas


class VialEmbedVerifier:
    """Pure OpenCV DNN cosine-similarity OOD verifier backed by MobileNetV2 ONNX embeddings."""

    def __init__(
        self,
        model_path: str | Path,
        bank_path: str | Path | None = None,
        min_vial_sim: float | None = None,
        min_margin: float | None = None,
        top_k: int = 3,
        imgsz: int = 128,
    ) -> None:
        self.model_path = str(model_path)
        self.bank_path = str(bank_path) if bank_path is not None else None
        self.imgsz = int(imgsz)
        self.top_k = max(1, int(top_k))
        self.net = None
        self.vial_embs: np.ndarray | None = None
        self.dod_embs: np.ndarray | None = None
        self.min_vial_sim = 0.50 if min_vial_sim is None else float(min_vial_sim)
        self.min_margin = 0.05 if min_margin is None else float(min_margin)

        mp = Path(model_path)
        if mp.is_file():
            self.net = cv2.dnn.readNetFromONNX(str(mp))

        if bank_path is not None and Path(bank_path).is_file():
            d = np.load(str(bank_path), allow_pickle=False)
            self.vial_embs = d["vial_embs"].astype(np.float32)
            self.dod_embs = d["dod_embs"].astype(np.float32) if "dod_embs" in d else np.zeros((0, self.vial_embs.shape[1]), np.float32)
            if min_vial_sim is None and "min_vial_sim" in d:
                self.min_vial_sim = float(np.asarray(d["min_vial_sim"]).ravel()[0])
            if min_margin is None and "min_margin" in d:
                self.min_margin = float(np.asarray(d["min_margin"]).ravel()[0])
            if "imgsz" in d:
                self.imgsz = int(np.asarray(d["imgsz"]).ravel()[0])

    @property
    def ready(self) -> bool:
        return self.net is not None and self.vial_embs is not None and len(self.vial_embs) > 0

    def embed(self, crop_bgr: np.ndarray) -> np.ndarray:
        if self.net is None or crop_bgr is None or crop_bgr.size == 0:
            return np.zeros((1280,), dtype=np.float32)
        rgb = _letterbox_rgb(crop_bgr, self.imgsz).astype(np.float32) * (1.0 / 255.0)
        norm = (rgb - IMAGENET_MEAN) / IMAGENET_STD
        blob = np.transpose(norm, (2, 0, 1))[None, :, :, :].astype(np.float32)
        self.net.setInput(blob)
        vec = self.net.forward().ravel().astype(np.float32)
        n = float(np.linalg.norm(vec))
        return vec / max(n, 1e-8)

    def verify(self, crop_bgr: np.ndarray) -> dict:
        if not self.ready or crop_bgr is None or crop_bgr.size == 0:
            return {"is_vial": True, "vial_sim": 1.0, "ood_sim": 0.0, "margin": 1.0}
        vec = self.embed(crop_bgr)
        v_sims = np.sort(np.sum(self.vial_embs * vec, axis=1))[::-1]
        k = min(self.top_k, len(v_sims))
        vial_sim = float(np.mean(v_sims[:k]))
        ood_sim = float(np.max(np.sum(self.dod_embs * vec, axis=1))) if self.dod_embs is not None and len(self.dod_embs) else 0.0
        margin = vial_sim - ood_sim
        is_vial = bool(vial_sim >= self.min_vial_sim and margin >= self.min_margin)
        return {
            "is_vial": is_vial,
            "vial_sim": round(vial_sim, 4),
            "ood_sim": round(ood_sim, 4),
            "margin": round(margin, 4),
        }
