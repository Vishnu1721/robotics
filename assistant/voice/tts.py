"""Text-to-speech with streaming (sentence by sentence) and interruption.

    tts = make_tts("say")            # macOS built-in voice (audible); "sim" = silent, timed
    h = tts.speak("Hello! I'm Nova.")  # returns at once; speech runs in a background thread
    h.started.wait(); h.stop(); h.wait()

Streaming: the simulated TTS speaks sentence by sentence (first sentence starts at once). macOS
`say` costs ~0.87 s of start-up per call (measured), so MacSayTTS speaks the whole reply in ONE
call instead of paying that per sentence. `stop()` interrupts at once (kills `say`).
"""

from __future__ import annotations

import re
import shutil
import subprocess
import threading
import time
from collections.abc import Callable

_SENTENCE = re.compile(r"(?<=[.!?])\s+")


def sentences(text: str) -> list[str]:
    return [s for s in (p.strip() for p in _SENTENCE.split(text.strip())) if s]


class SpeechHandle:
    def __init__(self, text: str):
        self.text = text
        self.started = threading.Event()  # first audio started
        self.done = threading.Event()
        self.interrupted = False
        self.t_request = time.monotonic()
        self.t_start: float | None = None
        self.t_end: float | None = None
        self.spoken: list[str] = []
        self._stop = threading.Event()
        self._proc: subprocess.Popen | None = None

    def stop(self) -> None:
        self.interrupted = True
        self._stop.set()
        p = self._proc
        if p and p.poll() is None:
            p.terminate()

    def wait(self, timeout: float | None = None) -> bool:
        return self.done.wait(timeout)

    @property
    def speaking(self) -> bool:
        return self.started.is_set() and not self.done.is_set()


class _BaseTTS:
    name = "base"
    split_sentences = True  # speak chunk by chunk (False = whole reply in one call)

    def speak(self, text: str) -> SpeechHandle:
        h = SpeechHandle(text)
        threading.Thread(target=self._run, args=(h,), daemon=True, name="tts").start()
        return h

    def _run(self, h: SpeechHandle) -> None:
        try:
            chunks = sentences(h.text) if self.split_sentences else [h.text.strip()]
            for s in (c for c in chunks if c):
                if h._stop.is_set():
                    break
                if not h.started.is_set():
                    h.t_start = time.monotonic()
                    h.started.set()
                self._say(s, h)
                if not h._stop.is_set():
                    h.spoken.append(s)
        finally:
            if not h.started.is_set():  # empty text: count as an instant start
                h.t_start = time.monotonic()
                h.started.set()
            h.t_end = time.monotonic()
            h.done.set()

    def _say(self, sentence: str, h: SpeechHandle) -> None:
        raise NotImplementedError


class SimulatedTTS(_BaseTTS):
    """Silent: 'speaks' for words/(wpm/60) seconds, interruptible. Prints the text if asked."""

    name = "sim"

    def __init__(self, wpm: float = 180.0, echo: Callable[[str], None] | None = None):
        self.wpm, self.echo = wpm, echo

    def _say(self, sentence: str, h: SpeechHandle) -> None:
        if self.echo:
            self.echo(sentence)
        h._stop.wait(len(sentence.split()) / (self.wpm / 60.0))


class MacSayTTS(_BaseTTS):
    """macOS `say` (built in, offline). out_file=... renders to audio instead of the speakers."""

    name = "say"
    split_sentences = False  # one process per reply: start-up (~0.87 s) is paid once

    def __init__(self, voice: str | None = None, rate_wpm: int = 190, out_file: str | None = None):
        if shutil.which("say") is None:
            raise RuntimeError("`say` not found (macOS only); use the sim TTS")
        self.voice, self.rate, self.out_file = voice, rate_wpm, out_file

    def _say(self, sentence: str, h: SpeechHandle) -> None:
        cmd = ["say", "-r", str(self.rate)] + (["-v", self.voice] if self.voice else [])
        cmd += (["-o", self.out_file] if self.out_file else []) + ["--", sentence]
        h._proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        h._proc.wait()


def make_tts(kind: str = "sim", **kw) -> _BaseTTS:
    if kind == "say":
        return MacSayTTS(**kw)
    if kind == "sim":
        return SimulatedTTS(**kw)
    raise ValueError(f"unknown TTS {kind!r} (say|sim)")
