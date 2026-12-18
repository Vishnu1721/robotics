"""Lightweight detection: people (via faces) and coloured objects. No large models.

  * person  : YuNet face detector (cv2.FaceDetectorYN, 230 KB ONNX in models/vision/, fetched by
              scripts/fetch_vision_models.sh). A visible face = a person. If the model file is
              missing, person detection is disabled (reported in `Detector.available`).
  * objects : HSV colour thresholds → "red_object", "green_object", "blue_object", "yellow_object"
              (e.g. coloured balls/cups). Thin outlines and tiny blobs are ignored.

Positions are reported in image coordinates: center x,y normalised to 0..1 (0,0 = top-left),
`region` = left / center / right third of the image, `area` = fraction of the image.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

# OpenCV 5 prints a harmless "Targets are not supported by the new graph engine" warning per model.
cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)

ROOT = Path(__file__).resolve().parents[2]
FACE_MODEL = ROOT / "models/vision/face_detection_yunet_2026may.onnx"

# OpenCV hue is 0..179. (lower, upper) HSV ranges; red wraps around 0.
COLOR_RANGES: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]] = {
    "red": [((0, 120, 80), (8, 255, 255)), ((172, 120, 80), (179, 255, 255))],
    "yellow": [((20, 120, 100), (34, 255, 255))],
    "green": [((40, 80, 60), (85, 255, 255))],
    "blue": [((100, 120, 60), (128, 255, 255))],
}


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    bbox: tuple[int, int, int, int]  # x, y, w, h in pixels
    center: tuple[float, float]  # normalised 0..1
    area: float  # fraction of image
    region: str  # left | center | right (image coordinates)

    def describe(self) -> str:
        return (
            f"{self.label} {self.region} (x={self.center[0]:.2f}, y={self.center[1]:.2f}, "
            f"{self.area * 100:.1f}% of image, conf {self.confidence:.2f})"
        )

    def as_dict(self) -> dict:
        return {
            "label": self.label,
            "confidence": round(self.confidence, 3),
            "bbox": self.bbox,
            "center": [round(c, 3) for c in self.center],
            "area": round(self.area, 4),
            "region": self.region,
        }


def _make(label: str, conf: float, x: int, y: int, w: int, h: int, W: int, H: int) -> Detection:
    cx, cy = (x + w / 2) / W, (y + h / 2) / H
    region = "left" if cx < 1 / 3 else "right" if cx > 2 / 3 else "center"
    return Detection(
        label, float(conf), (int(x), int(y), int(w), int(h)), (cx, cy), (w * h) / (W * H), region
    )


def detect_colored_objects(
    frame: np.ndarray, colors=COLOR_RANGES, min_area: float = 0.003, max_per_color: int = 3
) -> list[Detection]:
    H, W = frame.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)
    out = []
    for color, ranges in colors.items():
        mask = np.zeros((H, W), np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)  # drop specks / thin lines
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        found = []
        for c in contours:
            x, y, w, h = cv2.boundingRect(c)
            fill = cv2.countNonZero(mask[y : y + h, x : x + w]) / max(1, w * h)
            if (w * h) / (W * H) >= min_area and fill > 0.4:  # solid blobs, not outlines
                found.append(_make(f"{color}_object", fill, x, y, w, h, W, H))
        out += sorted(found, key=lambda d: -d.area)[:max_per_color]
    return out


class FaceDetector:
    def __init__(self, model: Path = FACE_MODEL, score: float = 0.7, max_width: int = 640):
        self.max_width = max_width
        self._det = cv2.FaceDetectorYN.create(str(model), "", (320, 320), score, 0.3, 50)

    def __call__(self, frame: np.ndarray) -> list[Detection]:
        H, W = frame.shape[:2]
        s = min(1.0, self.max_width / W)
        img = cv2.resize(frame, (int(W * s), int(H * s))) if s < 1 else frame
        self._det.setInputSize((img.shape[1], img.shape[0]))
        _, faces = self._det.detect(img)
        if faces is None:
            return []
        return [_make("person", f[-1], *(np.array(f[:4]) / s).astype(int), W, H) for f in faces]


class Detector:
    """Runs all available detectors on a BGR frame."""

    def __init__(self, face_model: Path | None = FACE_MODEL, colors=COLOR_RANGES):
        self.colors = colors
        self.faces = FaceDetector(face_model) if face_model and Path(face_model).exists() else None
        self.available = {"person(face)": self.faces is not None, "colored_objects": True}

    def detect(self, frame: np.ndarray) -> list[Detection]:
        if frame is None or frame.ndim != 3:
            raise ValueError("expected a BGR image")
        people = self.faces(frame) if self.faces else []
        return people + detect_colored_objects(frame, self.colors)


def annotate(frame: np.ndarray, dets: list[Detection]) -> np.ndarray:
    img = frame.copy()
    for d in dets:
        x, y, w, h = d.bbox
        color = (0, 255, 0) if d.label == "person" else (255, 255, 255)
        cv2.rectangle(img, (x, y), (x + w, y + h), color, 2)
        cv2.putText(
            img,
            f"{d.label} {d.region}",
            (x, max(12, y - 4)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            1,
            cv2.LINE_AA,
        )
    return img
