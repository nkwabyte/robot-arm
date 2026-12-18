"""Computer vision pipeline, Stage 1 vial/DOD detector, Stage 2 printed digit reader, and workbench overlay."""

from .system import (
    CameraManager,
    CameraSource,
    ClassicalDetector,
    VisionSystem,
    VisionWorker,
    YoloDetector,
    annotate,
    iou,
)

__all__ = [
    "CameraManager",
    "CameraSource",
    "ClassicalDetector",
    "VisionSystem",
    "VisionWorker",
    "YoloDetector",
    "annotate",
    "iou",
]
