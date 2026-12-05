"""YOLO object detection. This module ONLY detects objects; it does not decide what is an obstacle."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

import config
from analysis.region_analyzer import region_of_x


class ModelLoadError(RuntimeError):
    """Raised when the YOLO model cannot be loaded or downloaded."""


@dataclass(frozen=True)
class Detection:
    """One detected object, in the pixel coordinates of the frame given to detect()."""
    label: str
    confidence: float
    x1: int
    y1: int
    x2: int
    y2: int
    region: str  # LEFT / CENTRE / RIGHT, from the box centre

    @property
    def centre(self) -> tuple[int, int]:
        return ((self.x1 + self.x2) // 2, (self.y1 + self.y2) // 2)

    @property
    def width(self) -> int:
        return self.x2 - self.x1

    @property
    def height(self) -> int:
        return self.y2 - self.y1


class ObjectDetector:
    def __init__(self) -> None:
        # Imported here so the rest of the app (and tests) work even if ultralytics is missing.
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise ModelLoadError(
                "ultralytics is not installed. Run: pip install ultralytics"
            ) from exc

        # Anchor to the project folder so it works no matter where the command is run from.
        model_dir = Path(__file__).resolve().parent.parent / config.MODEL_DIR
        model_dir.mkdir(parents=True, exist_ok=True)
        model_path = model_dir / config.MODEL_NAME
        try:
            # If the file is missing, Ultralytics downloads the official weights to this path.
            self._model = YOLO(str(model_path))
        except Exception as exc:  # network failure, corrupt file, unknown model name...
            raise ModelLoadError(
                f"Could not load YOLO model '{model_path}': {exc}. "
                "Check your internet connection (first run downloads the weights) "
                "or place the .pt file in the models/ folder manually."
            ) from exc
        self._names: dict[int, str] = self._model.names

    def warmup(self, frame_shape: tuple[int, int, int] = (480, 640, 3)) -> None:
        """First inference is slow (graph setup). Do it once up front so FPS is not hit mid-run."""
        self.detect(np.zeros(frame_shape, dtype=np.uint8))

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Run YOLO on one BGR frame and return detections above the confidence threshold."""
        h, w = frame.shape[:2]
        results = self._model.predict(
            frame,
            imgsz=config.DETECT_IMGSZ,
            conf=config.DETECT_CONF_THRESHOLD,
            iou=config.DETECT_IOU_THRESHOLD,
            max_det=config.DETECT_MAX_OBJECTS,
            device="cpu",
            verbose=False,
        )
        detections: list[Detection] = []
        boxes = results[0].boxes
        if boxes is None:
            return detections
        for xyxy, conf, cls in zip(boxes.xyxy.tolist(), boxes.conf.tolist(), boxes.cls.tolist()):
            x1, y1, x2, y2 = (int(v) for v in xyxy)
            cx = (x1 + x2) // 2
            detections.append(Detection(
                label=self._names[int(cls)],
                confidence=float(conf),
                x1=x1, y1=y1, x2=x2, y2=y2,
                region=region_of_x(cx, w),
            ))
        return detections
