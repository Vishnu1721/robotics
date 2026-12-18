"""Voice session: streaming STT → brain → speech + gesture (in sync), with barge-in and latency.

                      ┌──────────── STT thread ────────────┐
   microphone/script →│ partial … partial … FINAL          │→ queue
                      └────────────────────────────────────┘
   main loop:  partial while robot is speaking/moving → INTERRUPT (stop speech + cancel gesture)
               final → brain.respond (gestures validated, deferred) → tts.speak(reply)
                       → when the first audio starts → start the gesture   (speech/gesture sync)

Latency per turn (ms):  brain = final transcript → reply ready
                        speech_start = final transcript → first audio
                        gesture_skew = gesture start − first audio (≈0 = in sync)
Interruptions:           stop_ms = first interrupting word → speech stopped + cancel requested
"""

from __future__ import annotations

import queue
import statistics
import threading
import time
from dataclasses import asdict, dataclass

from ..brain.persona import NAME
from .stt import TranscriptEvent
from .tts import SpeechHandle


@dataclass
class TurnMetrics:
    user: str
    reply: str
    source: str
    gesture: str | None
    brain_ms: float
    speech_start_ms: float
    gesture_skew_ms: float | None
    interrupted: bool = False


class VoiceSession:
    def __init__(self, brain, tts, log=None, out=print, interrupt_min_words: int = 1):
        self.brain, self.tts = brain, tts
        self.controller = brain.controller
        self.log = log or brain.log
        self.out = out
        self.interrupt_min_words = interrupt_min_words
        self.turns: list[TurnMetrics] = []
        self.interruptions: list[dict] = []
        self._speech: SpeechHandle | None = None
        self._turn: TurnMetrics | None = None

    # -------------------------------------------------------------- state
    def performing(self) -> bool:
        return bool(self._speech and not self._speech.done.is_set()) or self.controller.busy

    def interrupt(self, ev: TranscriptEvent) -> None:
        t0 = time.monotonic()
        if self._speech:
            self._speech.stop()
        cancelled = self.controller.cancel("barge-in")
        if self._speech:
            self._speech.wait(2)
        stop_ms = round((time.monotonic() - t0) * 1000, 1)
        heard_ms = round((t0 - ev.t) * 1000, 1)
        if self._turn:
            self._turn.interrupted = True
        rec = {
            "partial": ev.text,
            "stop_ms": stop_ms,
            "detect_ms": heard_ms,
            "gesture_cancelled": cancelled,
        }
        self.interruptions.append(rec)
        self.log.event("voice.interrupt", **rec)
        self.out(f"   ✋ interrupted by “{ev.text}” (stopped in {stop_ms} ms)")

    # --------------------------------------------------------------- turn
    def handle_final(self, ev: TranscriptEvent) -> TurnMetrics:
        self.out(f"🗣  you: {ev.text}")
        reply = self.brain.respond(ev.text)
        t_reply = time.monotonic()
        self.out(f"🤖 {NAME}: {reply.text}   [{reply.source}]")
        try:
            speech = self.tts.speak(reply.text)
        except Exception as e:  # noqa: BLE001  recovery: keep going with the silent voice
            from .tts import SimulatedTTS

            self.log.event("voice.tts_fallback", error=repr(e)[:200])
            self.tts = SimulatedTTS()
            speech = self.tts.speak(reply.text)
        self._speech = speech
        speech.started.wait(5)
        gesture, skew = None, None
        if reply.pending:  # start the validated gesture together with the first audio
            res = self.controller.execute(reply.pending[0])
            if res.get("ok"):
                gesture = res["started"]
                skew = round((time.monotonic() - speech.t_start) * 1000, 1)
            else:
                self.out(f"   ✗ {res.get('error')}")
        m = TurnMetrics(
            ev.text,
            reply.text,
            reply.source,
            gesture,
            brain_ms=round((t_reply - ev.t) * 1000, 1),
            speech_start_ms=round((speech.t_start - ev.t) * 1000, 1),
            gesture_skew_ms=skew,
        )
        self._turn = m
        self.turns.append(m)
        self.log.event("voice.turn", **asdict(m))
        return m

    # --------------------------------------------------------------- loop
    def run(self, stt, idle_timeout_s: float = 30.0) -> dict:
        q: queue.Queue = queue.Queue()
        done = object()

        def pump() -> None:
            try:
                for ev in stt.stream():
                    q.put(ev)
            finally:
                q.put(done)

        threading.Thread(target=pump, daemon=True, name="stt").start()
        try:
            while True:
                try:
                    ev = q.get(timeout=idle_timeout_s)
                except queue.Empty:
                    self.log.event("voice.idle_timeout", seconds=idle_timeout_s)
                    break
                if ev is done:
                    break
                if not ev.is_final:
                    if self.performing() and len(ev.text.split()) >= self.interrupt_min_words:
                        self.interrupt(ev)
                    continue
                self.handle_final(ev)
        except KeyboardInterrupt:
            self.out("   (Ctrl+C) stopping")
        finally:
            if self._speech:
                self._speech.wait(30)
            self.controller.wait(30)
        return self.summary()

    def summary(self) -> dict:
        def stats(vals):
            vals = [v for v in vals if v is not None]
            return (
                {
                    "n": len(vals),
                    "median": round(statistics.median(vals), 1),
                    "max": round(max(vals), 1),
                }
                if vals
                else {"n": 0}
            )

        return {
            "turns": len(self.turns),
            "brain_ms": stats([t.brain_ms for t in self.turns]),
            "speech_start_ms": stats([t.speech_start_ms for t in self.turns]),
            "gesture_skew_ms": stats([t.gesture_skew_ms for t in self.turns]),
            "interruptions": len(self.interruptions),
            "interrupt_stop_ms": stats([i["stop_ms"] for i in self.interruptions]),
        }
