"""Multimodal Humanoid AI Assistant: command-line entry point (simulation only).

uv run python -m assistant                   # text chat + /commands (LLM if key set, else rules)
uv run python -m assistant --offline         # force the offline rule-based brain
uv run python -m assistant --say "wave twice" --say "status"     # scripted, non-interactive
uv run python -m assistant vision --images tests/assets/vision   # Phase 3 (see --help)
uv run python -m assistant voice  --script "hello" --script "wave twice"  # Phase 4
uv run python -m assistant demo               # Phase 5: end-to-end scripted demo
"""

from __future__ import annotations

import argparse
import os
import sys
from datetime import datetime
from pathlib import Path

from .brain.agent import Brain
from .brain.llm import llm_from_env
from .log import EventLog
from .robot import RobotController
from .textui import TextUI, print_event

ROOT = Path(__file__).resolve().parents[1]


def build(offline: bool, realtime: bool = True, quiet: bool = False, robot: str = "g1"):
    """Wire the components once; every mode (text, vision, voice, demo) shares them."""
    log_dir = Path(os.environ.get("ASSISTANT_LOG_DIR", ROOT / "logs"))  # tests use a tmp dir
    log = EventLog(log_dir / f"assistant-{datetime.now():%Y%m%d}.jsonl")
    controller = RobotController(
        robot=robot, realtime=realtime, log=log, on_event=None if quiet else print_event
    )
    llm = None if offline else llm_from_env()
    brain = Brain(controller, llm=llm, log=log)
    log.event("app.start", brain=brain.mode, robot=controller.adapter.name, realtime=realtime)
    return log, controller, brain


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("mode", nargs="?", default="text", choices=["text", "vision", "voice", "demo"])
    ap.add_argument("--offline", action="store_true", help="never call the LLM")
    ap.add_argument("--robot", default="g1", choices=["g1", "arm"])
    ap.add_argument("--say", action="append", default=[], help="text mode: scripted input lines")
    args, rest = ap.parse_known_args(argv)

    if args.mode == "vision":
        from .vision.run import main as vision_main

        return vision_main(rest, offline=args.offline)
    if args.mode == "voice":
        from .voice.run import main as voice_main

        return voice_main(rest, offline=args.offline)
    if args.mode == "demo":
        from .demo import main as demo_main

        return demo_main(rest, offline=args.offline)

    log, controller, brain = build(args.offline, robot=args.robot)
    print(
        f"brain: {brain.mode}  ·  robot: {controller.adapter.name} (simulation)  ·  log: {log.path}"
    )
    ui = TextUI(controller, brain)
    if args.say:
        for line in args.say:
            print(f"you> {line}")
            ui.handle(line)
            controller.wait(60)
        controller.close()
        return 0
    ui.loop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
