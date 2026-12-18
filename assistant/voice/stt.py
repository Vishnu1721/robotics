"""Streaming speech-to-text interface.

An STT engine yields TranscriptEvents while the user speaks: several partial results (growing
text) followed by one final result per utterance. The voice session reacts to partials (barge-in
interruption) and sends finals to the brain.

Engines:
  ScriptedSTT  emulates a streaming recogniser from text: words arrive at a speaking rate, with
               pauses between utterances. Deterministic, so it's used for demos and tests.
  (A real engine, e.g. faster-whisper or Apple Speech, would implement the same `stream()`;
   not installed. See docs/HACKATHON_UPDATE.md "Voice limitations".)
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass


@dataclass(frozen=True)
class TranscriptEvent:
    text: str
    is_final: bool
    t: float  # monotonic time when the event was produced


@dataclass
class Utterance:
    text: str
    pause_before_s: float = 0.5  # silence before the user starts this utterance


class ScriptedSTT:
    """Emulates streaming recognition: one partial per word, then a final ~endpoint_s later."""

    def __init__(
        self,
        utterances: list[Utterance | str],
        words_per_s: float = 3.0,
        endpoint_s: float = 0.3,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.utterances = [u if isinstance(u, Utterance) else Utterance(u) for u in utterances]
        self.word_s = 1.0 / words_per_s
        self.endpoint_s = endpoint_s  # silence needed to decide the utterance ended
        self.sleep, self.clock = sleep, clock

    def stream(self) -> Iterator[TranscriptEvent]:
        for u in self.utterances:
            self.sleep(u.pause_before_s)
            words = u.text.split()
            for i in range(1, len(words) + 1):
                self.sleep(self.word_s)
                yield TranscriptEvent(" ".join(words[:i]), False, self.clock())
            self.sleep(self.endpoint_s)
            yield TranscriptEvent(u.text, True, self.clock())
