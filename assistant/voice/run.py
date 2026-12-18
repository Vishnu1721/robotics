"""Voice mode: streaming STT (scripted) → brain → TTS + synchronized gestures, with barge-in.

uv run python -m assistant voice                       # built-in demo script, silent TTS
uv run python -m assistant voice --tts say             # speak through the Mac speakers
uv run python -m assistant voice --script "hello I'm Sam" --script "wave twice@1.0"
    (text@seconds = pause before that utterance; a short pause while the robot is still
     speaking/moving demonstrates interruption)
"""

from __future__ import annotations

import argparse
import json

from .session import VoiceSession
from .stt import ScriptedSTT, Utterance
from .tts import make_tts

DEMO_SCRIPT = [
    Utterance("hello my name is Sam", 0.3),
    Utterance("please wave three times", 6.5),  # after the greeting finished
    Utterance("stop", 1.5),  # arrives mid-wave → barge-in, then cancel
    Utterance("raise your left hand", 1.5),
]


def parse_script(items: list[str]) -> list[Utterance]:
    out = []
    for it in items:
        text, _, pause = it.partition("@")
        out.append(Utterance(text.strip(), float(pause) if pause else 1.0))
    return out


def main(argv: list[str] | None = None, offline: bool = False) -> int:
    ap = argparse.ArgumentParser(
        prog="assistant voice", description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    ap.add_argument("--script", action="append", default=[], help="utterance[@pause_s]")
    ap.add_argument("--tts", choices=["sim", "say"], default="sim")
    ap.add_argument("--wps", type=float, default=3.0, help="scripted speaking rate, words/s")
    args = ap.parse_args(argv)

    from ..__main__ import build

    log, controller, brain = build(offline=offline)
    brain.defer_gestures = True
    tts = make_tts(args.tts)
    session = VoiceSession(brain, tts, log)
    stt = ScriptedSTT(parse_script(args.script) if args.script else DEMO_SCRIPT, args.wps)
    print(f"voice: STT=scripted (streaming emulation), TTS={tts.name}, brain={brain.mode}")
    summary = session.run(stt)
    controller.close()
    print("\nlatency summary (ms):\n" + json.dumps(summary, indent=2))
    log.event("voice.summary", **summary)
    return 0
