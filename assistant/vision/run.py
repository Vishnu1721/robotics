"""Vision mode: frames → detections (with positions) → permitted simulated gestures.

uv run python -m assistant vision                         # prerecorded samples (generated)
uv run python -m assistant vision --images path/a.jpg dir/ --annotate logs/vision
uv run python -m assistant vision --camera 0 --frames 100 # webcam (needs Camera permission)
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from .detect import Detector, annotate
from .make_samples import DEFAULT_OUT, generate
from .reactions import ReactionEngine
from .sources import CameraError, camera_frames, image_frames


def main(argv: list[str] | None = None, offline: bool = False) -> int:
    ap = argparse.ArgumentParser(
        prog="assistant vision", description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--images", nargs="+", help="image files and/or directories")
    src.add_argument("--camera", type=int, help="webcam index (e.g. 0)")
    ap.add_argument("--frames", type=int, default=50, help="camera: number of frames")
    ap.add_argument("--annotate", type=Path, help="save annotated frames to this directory")
    ap.add_argument("--no-wait", action="store_true", help="don't wait for gestures between images")
    args = ap.parse_args(argv)

    from ..__main__ import build

    log, controller, brain = build(offline=offline)
    detector = Detector()
    engine = ReactionEngine(brain, confirm_frames=2 if args.camera is not None else 1)
    print(f"detectors: {detector.available}")
    if args.camera is not None:
        frames = camera_frames(args.camera, args.frames)
    else:
        paths = args.images or [str(p) for p in generate(DEFAULT_OUT)]
        frames = image_frames(paths)
    try:
        for name, frame in frames:
            try:
                with log.timer("vision.frame", frame=name) as t:
                    dets = detector.detect(frame)
                    t["detections"] = [d.as_dict() for d in dets]
            except Exception as e:  # noqa: BLE001  recovery: skip the bad frame, keep going
                log.event("vision.error", frame=name, error=repr(e)[:200])
                print(f"[{name}] skipped: {e}")
                continue
            print(f"[{name}] " + ("; ".join(d.describe() for d in dets) or "nothing detected"))
            for r in engine.step(dets):
                res = r["result"]
                status = f"▶ {res['started']}" if res.get("ok") else f"✗ {res.get('error')}"
                print(f"   🤖 {r['say']}  ({r['rule']} → {r['action']}: {status})")
            if args.annotate:
                args.annotate.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.annotate / f"{Path(name).stem}.jpg"), annotate(frame, dets))
            if args.camera is None and not args.no_wait:
                controller.wait(30)
    except CameraError as e:
        print(f"camera error: {e}")
        return 1
    finally:
        controller.close()
    return 0
