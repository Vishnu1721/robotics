"""Phase 4: streaming STT (scripted), TTS (sim + macOS say to file), sync, barge-in, latency."""

import shutil
import sys
import time

import pytest

pytest.importorskip("mujoco")

from assistant.brain.agent import Brain
from assistant.log import EventLog
from assistant.registry import validate
from assistant.robot import RobotController
from assistant.voice.session import VoiceSession
from assistant.voice.stt import ScriptedSTT, Utterance
from assistant.voice.tts import MacSayTTS, SimulatedTTS, sentences


# --------------------------------------------------------------------- STT
def test_scripted_stt_streams_partials_then_final():
    slept = []
    clock = {"t": 0.0}

    def sleep(s):
        slept.append(s)
        clock["t"] += s

    stt = ScriptedSTT(
        [Utterance("wave two times", 0.5)],
        words_per_s=4,
        endpoint_s=0.3,
        sleep=sleep,
        clock=lambda: clock["t"],
    )
    evs = list(stt.stream())
    assert [(e.text, e.is_final) for e in evs] == [
        ("wave", False),
        ("wave two", False),
        ("wave two times", False),
        ("wave two times", True),
    ]
    assert slept == [0.5, 0.25, 0.25, 0.25, 0.3]
    assert evs[-1].t == pytest.approx(1.55)


# --------------------------------------------------------------------- TTS
def test_sentences():
    assert sentences("Hi Sam! I'm Nova. Ready?") == ["Hi Sam!", "I'm Nova.", "Ready?"]
    assert sentences("  ") == []


def test_sim_tts_streams_and_interrupts():
    h = SimulatedTTS(wpm=60).speak("One two. Three four five six seven.")  # ~7 s if not stopped
    assert h.started.wait(1)
    time.sleep(0.2)
    t0 = time.monotonic()
    h.stop()
    assert h.wait(1) and (time.monotonic() - t0) < 0.2
    assert h.interrupted and h.spoken == []


@pytest.mark.skipif(sys.platform != "darwin" or not shutil.which("say"), reason="macOS say")
def test_mac_say_renders_to_file_and_can_be_interrupted(tmp_path):
    out = tmp_path / "s.aiff"
    h = MacSayTTS(out_file=str(out)).speak("Hello. I am Nova.")
    assert h.wait(20) and out.stat().st_size > 1000 and h.spoken == ["Hello. I am Nova."]
    h = MacSayTTS(out_file=str(out)).speak("A very long sentence " * 30)
    h.started.wait(5)
    time.sleep(0.2)
    h.stop()
    assert h.wait(3) and h.interrupted


# ----------------------------------------------------------------- session
def session(realtime=True, tts=None):
    c = RobotController(realtime=realtime, log=EventLog())
    b = Brain(c, defer_gestures=True)
    out: list[str] = []
    return VoiceSession(b, tts or SimulatedTTS(wpm=600), out=out.append), c, out


def test_deferred_gesture_starts_with_speech():
    s, c, _out = session(realtime=False)
    summary = s.run(
        ScriptedSTT([Utterance("please wave once", 0.05)], words_per_s=50, endpoint_s=0.01)
    )
    t = s.turns[0]
    assert t.gesture == "wave" and t.source == "rules"
    assert 0 <= t.gesture_skew_ms < 50  # gesture started right after the first audio
    assert t.speech_start_ms < 100 and t.brain_ms < 100
    assert summary["turns"] == 1 and summary["gesture_skew_ms"]["n"] == 1
    assert c.last_outcome.state.value == "SUCCEEDED"
    started = c.log.find("action.started")[0]["t_ms"]
    turn = c.log.find("voice.turn")[0]["t_ms"]
    assert started <= turn  # gesture logged before the turn record is written
    c.close()


def test_brain_defers_only_gestures():
    c = RobotController(realtime=False, log=EventLog())
    b = Brain(c, defer_gestures=True)
    r = b.respond("raise your hand")
    assert r.actions[0]["result"]["scheduled"] == "raise_hand" and len(r.pending) == 1
    assert c.last_outcome is None and not c.busy  # nothing moved yet
    r2 = b.respond("what are you doing")
    assert r2.pending == [] and r2.actions[0]["result"]["ok"]  # queries run immediately
    c.close()


def test_barge_in_stops_speech_and_cancels_gesture():
    s, c, out = session(realtime=True, tts=SimulatedTTS(wpm=60))  # slow speech, long gesture
    stt = ScriptedSTT(
        [Utterance("please wave five times", 0.05), Utterance("stop", 1.0)],
        words_per_s=20,
        endpoint_s=0.05,
    )
    summary = s.run(stt)
    assert summary["interruptions"] == 1
    assert s.interruptions[0]["gesture_cancelled"] is True
    assert s.interruptions[0]["stop_ms"] < 200
    assert s.turns[0].interrupted is True
    assert c.last_outcome.state.value == "CANCELLED"
    assert any("interrupted" in line for line in out)
    c.close()


def test_no_interrupt_when_idle():
    s, c, _out = session(realtime=False)
    # the greeting reply takes ~0.7 s to "say" at 600 wpm: wait 1.5 s so the robot is idle
    s.run(
        ScriptedSTT(
            [Utterance("hello", 0.01), Utterance("what are you doing", 1.5)],
            words_per_s=50,
            endpoint_s=0.01,
        )
    )
    assert s.interruptions == [] and len(s.turns) == 2
    c.close()


def test_busy_gesture_reported_not_queued():
    s, c, _out = session(realtime=True)
    c.execute(validate("wave", {"times": 3}))  # robot already moving
    r = s.brain.respond("raise your hand")
    assert r.actions[0]["result"]["ok"] is False and "busy" in r.actions[0]["result"]["error"]
    c.close()
