"""End-to-end demo: robot control → brain → vision → voice, sharing ONE robot/brain/log.

uv run python -m assistant demo              # realtime (~45 s), silent simulated voice
uv run python -m assistant demo --tts say    # robot speaks through the Mac speakers
uv run python -m assistant demo --fast       # no realtime pacing (~5 s), for checks
"""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter

from .textui import TextUI
from .vision.detect import Detector
from .vision.make_samples import DEFAULT_OUT, generate
from .vision.reactions import ReactionEngine
from .vision.sources import image_frames
from .voice.run import DEMO_SCRIPT
from .voice.session import VoiceSession
from .voice.stt import ScriptedSTT
from .voice.tts import make_tts


def banner(title: str) -> None:
    print(f"\n{'=' * 70}\n{title}\n{'=' * 70}")


def main(argv: list[str] | None = None, offline: bool = False) -> int:
    ap = argparse.ArgumentParser(
        prog="assistant demo", description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    ap.add_argument("--tts", choices=["sim", "say"], default="sim")
    ap.add_argument("--fast", action="store_true")
    args = ap.parse_args(argv)

    from .__main__ import build

    t0 = time.monotonic()
    log, controller, brain = build(offline=offline, realtime=not args.fast)
    tts = make_tts(args.tts)
    ui = TextUI(controller, brain)
    print(
        f"brain={brain.mode} · robot={controller.adapter.name} (simulation) · tts={tts.name} · "
        f"log={log.path}"
    )

    banner("1/4 Robot control: direct commands, inspection, cancellation")
    for line in [
        "/status",
        "/joints right_elbow",
        "/raise left",
        "/wait",
        "/lower",
        "/wait",
        "/wave 3",
    ]:
        print(f"you> {line}")
        ui.handle(line)
    time.sleep(0 if args.fast else 1.5)
    print("you> /cancel")
    ui.handle("/cancel")
    controller.wait(30)

    banner("2/4 Intelligence: natural language → validated actions")
    for line in [
        "Hi! My name is Sam",
        "please wave 9 times",
        "can you dance?",
        "raise your left hand",
        "put your arms down",
    ]:
        print(f"you> {line}")
        ui.handle(line)
        controller.wait(30)

    banner("3/4 Vision: prerecorded frames → detections → permitted gestures")
    detector = Detector()
    engine = ReactionEngine(brain)
    print(f"detectors: {detector.available}")
    for name, frame in image_frames([str(p) for p in generate(DEFAULT_OUT)]):
        dets = detector.detect(frame)
        print(f"[{name}] " + ("; ".join(d.describe() for d in dets) or "nothing detected"))
        for r in engine.step(dets):
            print(
                f"   🤖 {r['say']}  ({r['action']}: {'ok' if r['result'].get('ok') else r['result']})"
            )
            tts.speak(r["say"]).wait(10)
        controller.wait(30)

    banner("4/4 Voice: streaming STT → speech + synchronized gestures, with barge-in")
    brain.defer_gestures = True
    summary = VoiceSession(brain, tts, log).run(ScriptedSTT(DEMO_SCRIPT))
    brain.defer_gestures = False

    banner("Summary")
    controller.close()
    finished = Counter(e["state"] for e in log.find("action.finished"))
    result = {
        "wall_s": round(time.monotonic() - t0, 1),
        "actions_finished": dict(finished),
        "actions_rejected_by_validation": len(log.find("action.invalid")),
        "vision_reactions": len(log.find("vision.reaction")),
        "voice": summary,
        "log_file": str(log.path),
    }
    print(json.dumps(result, indent=2))
    log.event("demo.summary", **result)
    return 0
