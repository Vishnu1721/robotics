"""Frame sources: webcam (OpenCV) or prerecorded images. Both yield (name, BGR frame)."""

from __future__ import annotations

import time
from collections.abc import Iterator
from pathlib import Path

import cv2
import numpy as np

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


class CameraError(RuntimeError):
    pass


def image_frames(paths: list[Path | str]) -> Iterator[tuple[str, np.ndarray]]:
    """Files and/or directories (sorted by name)."""
    files: list[Path] = []
    for p in map(Path, paths):
        files += (
            sorted(f for f in p.iterdir() if f.suffix.lower() in IMAGE_EXT) if p.is_dir() else [p]
        )
    if not files:
        raise FileNotFoundError(f"no images found in {paths}")
    for f in files:
        img = cv2.imread(str(f))
        if img is None:
            raise ValueError(f"cannot read image {f}")
        yield f.name, img


def camera_frames(
    index: int = 0, max_frames: int | None = None, fps: float = 5.0, width: int = 640
) -> Iterator[tuple[str, np.ndarray]]:
    """Webcam frames at ~fps. On macOS the terminal app needs Camera permission
    (System Settings → Privacy & Security → Camera). Raises CameraError if no frames arrive."""
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise CameraError(f"cannot open camera {index} (permission? try --images instead)")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    try:
        n = 0
        period = 1.0 / fps
        while max_frames is None or n < max_frames:
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                raise CameraError(f"camera {index} returned no frame")
            n += 1
            yield f"camera{index}_{n:05d}", frame
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    finally:
        cap.release()
