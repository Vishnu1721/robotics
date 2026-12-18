"""Phase 5: integration (all modes through one entry point), recovery, watchdog, logging."""

import json

import cv2
import numpy as np
import pytest

pytest.importorskip("mujoco")

from assistant.__main__ import main
from assistant.log import EventLog
from assistant.registry import validate
from assistant.robot import RobotController
from assistant.vision.detect import FACE_MODEL


@pytest.fixture(autouse=True)
def tmp_logs(tmp_path, monkeypatch):
    monkeypatch.setenv("ASSISTANT_LOG_DIR", str(tmp_path / "logs"))
    return tmp_path / "logs"


def read_log(d):
    files = list(d.glob("assistant-*.jsonl"))
    assert len(files) == 1
    return [json.loads(line) for line in files[0].read_text().splitlines()]  # every line is JSON


def test_text_mode_scripted(capsys, tmp_logs):
    assert (
        main(["--offline", "--say", "hello", "--say", "/joints elbow", "--say", "wave 9 times"])
        == 0
    )
    out = capsys.readouterr().out
    assert "brain: rules" in out and "right_elbow_joint" in out and "above 5" in out
    events = {e["event"] for e in read_log(tmp_logs)}
    assert {
        "app.start",
        "action.started",
        "action.finished",
        "action.invalid",
        "brain.reply",
    } <= events


@pytest.mark.skipif(not FACE_MODEL.exists(), reason="run scripts/fetch_vision_models.sh")
def test_full_demo_fast(capsys, tmp_logs):
    assert main(["--offline", "demo", "--fast"]) == 0
    out = capsys.readouterr().out
    summary = json.loads(out[out.rindex("\n{\n") + 1 :])  # top-level JSON printed last
    assert summary["actions_finished"].get("SUCCEEDED", 0) >= 8
    assert summary["actions_rejected_by_validation"] == 1
    assert summary["vision_reactions"] == 2
    assert summary["voice"]["turns"] == 4
    log = read_log(tmp_logs)
    assert any(e["event"] == "demo.summary" for e in log)
    assert not any(e["event"] == "recovery.reset" for e in log)  # nothing failed


def test_vision_mode_skips_bad_frames(capsys, tmp_logs, tmp_path, monkeypatch):
    img = np.full((240, 320, 3), 140, np.uint8)
    cv2.circle(img, (60, 120), 30, (30, 30, 220), -1)
    for n in ("a.png", "b.png"):
        cv2.imwrite(str(tmp_path / n), img)
    from assistant.vision import detect

    orig, calls = detect.Detector.detect, {"n": 0}

    def flaky(self, frame):
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("corrupt frame")
        return orig(self, frame)

    monkeypatch.setattr(detect.Detector, "detect", flaky)
    assert (
        main(["--offline", "vision", "--images", str(tmp_path / "a.png"), str(tmp_path / "b.png")])
        == 0
    )
    out = capsys.readouterr().out
    assert "[a.png] skipped: corrupt frame" in out and "[b.png] red_object left" in out
    assert any(e["event"] == "vision.error" for e in read_log(tmp_logs))


def test_voice_mode(capsys, tmp_logs):
    assert main(["--offline", "voice", "--script", "hello@0.05", "--wps", "50"]) == 0
    out = capsys.readouterr().out
    assert "Hi there! I'm Nova" in out and '"turns": 1' in out


def test_failed_action_resets_simulation(monkeypatch):
    c = RobotController(realtime=False, log=EventLog())
    calls = {"n": 0}
    orig = c.adapter.sim.step

    def diverge(n=1):
        calls["n"] += 1
        if calls["n"] > 50:
            raise FloatingPointError("simulation diverged")
        orig(n)

    monkeypatch.setattr(c.adapter.sim, "step", diverge)
    c.execute(validate("wave"))
    o = c.wait(10)
    assert o.state.value == "FAILED"
    assert c.log.find("recovery.reset")
    monkeypatch.setattr(c.adapter.sim, "step", orig)
    c.execute(validate("raise_hand"))  # robot usable again after recovery
    assert c.wait(10).state.value == "SUCCEEDED"


def test_watchdog_cancels_overrunning_action():
    c = RobotController(realtime=True, log=EventLog())
    c.watchdog_factor = 0.0  # limit = 0 × planned + 5 s
    orig = c.adapter.step
    c.adapter.step = lambda: (__import__("time").sleep(0.01), orig())  # sim 5× slower than real
    c.execute(validate("wave", {"times": 5}))
    o = c.wait(30)
    assert o.state.value == "CANCELLED" and "watchdog" in o.message
    assert c.log.find("watchdog.cancel")


def test_tts_failure_falls_back(monkeypatch):
    from assistant.brain.agent import Brain
    from assistant.voice.session import VoiceSession
    from assistant.voice.stt import ScriptedSTT, Utterance

    class BrokenTTS:
        name = "broken"

        def speak(self, text):
            raise RuntimeError("audio device missing")

    c = RobotController(realtime=False, log=EventLog())
    s = VoiceSession(Brain(c, defer_gestures=True), BrokenTTS(), out=lambda *_: None)
    s.run(ScriptedSTT([Utterance("hello", 0.01)], words_per_s=50, endpoint_s=0.01))
    assert len(s.turns) == 1 and c.log.find("voice.tts_fallback")
    c.close()
