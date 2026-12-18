"""Generate a prerecorded test sequence (640×480 PNGs) for the vision pipeline.

    uv run python -m assistant.vision.make_samples [out_dir]     # default models/vision/samples

Scenes: empty room → person (real face cropped from models/vision/sample_faces.jpg, if fetched)
→ person + red ball → blue cup on the right → empty. Objects are drawn synthetically.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

from .detect import FACE_MODEL, ROOT, FaceDetector

SAMPLE_PHOTO = ROOT / "models/vision/sample_faces.jpg"
DEFAULT_OUT = ROOT / "models/vision/samples"


def _room(seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    img = np.full((480, 640, 3), (150, 145, 140), np.uint8)  # grey wall (BGR)
    img[330:] = (90, 100, 110)  # floor
    noise = rng.integers(-8, 8, img.shape, dtype=np.int16)
    return np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)


def _face_crop() -> np.ndarray | None:
    if not (SAMPLE_PHOTO.exists() and FACE_MODEL.exists()):
        return None
    photo = cv2.imread(str(SAMPLE_PHOTO))
    faces = FaceDetector()(photo)
    if not faces:
        return None
    f = max(faces, key=lambda d: d.area)
    x, y, w, h = f.bbox
    # Tight crop: one face only (the source photo is a crowded selfie with drawn boxes).
    mx, my = int(0.12 * w), int(0.18 * h)
    crop = photo[max(0, y - my) : y + h + my, max(0, x - mx) : x + w + mx]
    return cv2.resize(crop, (150, int(150 * crop.shape[0] / crop.shape[1])))


def _paste(img: np.ndarray, patch: np.ndarray, cx: int, top: int) -> None:
    h, w = patch.shape[:2]
    x0 = cx - w // 2
    img[top : top + h, x0 : x0 + w] = patch


def generate(out: Path = DEFAULT_OUT) -> list[Path]:
    out.mkdir(parents=True, exist_ok=True)
    face = _face_crop()
    scenes: list[tuple[str, np.ndarray]] = []
    scenes.append(("01_empty.png", _room(1)))
    if face is not None:
        a = _room(2)
        _paste(a, face, 200, 60)  # person on the image's left
        scenes.append(("02_person_left.png", a))
        b = a.copy()
        cv2.circle(b, (470, 380), 45, (30, 30, 220), -1)  # red ball (BGR)
        scenes.append(("03_person_and_red_ball.png", b))
    c = _room(3)
    cv2.rectangle(c, (500, 300), (580, 420), (200, 80, 20), -1)  # blue cup, right
    scenes.append(("04_blue_cup_right.png", c))
    scenes.append(("05_empty.png", _room(4)))
    paths = []
    for name, img in scenes:
        p = out / name
        cv2.imwrite(str(p), img)
        paths.append(p)
    return paths


if __name__ == "__main__":
    paths = generate(Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUT)
    print("\n".join(str(p) for p in paths))
    if not any("person" in p.name for p in paths):
        print("(no person scenes: run scripts/fetch_vision_models.sh first)")
