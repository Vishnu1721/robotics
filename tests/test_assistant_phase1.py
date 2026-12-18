"""Phase 1: registry validation, RobotController, text interface (simulation only)."""

import threading

import pytest

pytest.importorskip("mujoco")

from assistant.log import EventLog
from assistant.registry import REGISTRY, ActionValidationError, tool_schemas, validate
from assistant.robot import RobotController
from assistant.textui import TextUI, parse_command


# ----------------------------------------------------------------- registry
def test_registry_contents():
    assert set(REGISTRY) == {
        "greet",
        "wave",
        "raise_hand",
        "lower_hands",
        "get_status",
        "get_joints",
        "cancel",
    }


@pytest.mark.parametrize(
    ("name", "args", "msg"),
    [
        ("dance", {}, "not allowed"),
        ("wave", {"times": 0}, "below"),
        ("wave", {"times": 6}, "above"),
        ("wave", {"times": 2.5}, "whole number"),
        ("wave", {"times": "lots"}, "integer"),
        ("wave", {"times": True}, "integer"),
        ("greet", {"arm": "middle"}, "one of"),
        ("greet", {"speed": 9}, "unknown argument"),
        ("get_joints", {"filter": 3}, "string"),
    ],
)
def test_validate_rejects(name, args, msg):
    with pytest.raises(ActionValidationError, match=msg):
        validate(name, args)


def test_validate_defaults_coercion_and_mapping():
    c = validate("wave", {"times": "2", "arm": "left"})
    assert c.args == {"times": 2, "arm": "left"}
    assert c.gesture_params() == {"cycles": 2, "arm": "left"}
    assert validate("greet").gesture_params() == {"cycles": 2, "arm": "right"}


def test_tool_schemas_match_registry():
    tools = {t["name"]: t for t in tool_schemas()}
    assert set(tools) == set(REGISTRY)
    wave = tools["wave"]["input_schema"]
    assert wave["additionalProperties"] is False
    assert wave["properties"]["times"] == {
        "type": "integer",
        "description": "number of waves",
        "minimum": 1,
        "maximum": 5,
    }


# --------------------------------------------------------------- controller
@pytest.fixture
def ctl():
    c = RobotController(realtime=False, log=EventLog())
    yield c
    c.close()


def test_each_gesture_succeeds(ctl):
    for name, args in [
        ("greet", {}),
        ("wave", {"times": 1, "arm": "left"}),
        ("raise_hand", {}),
        ("lower_hands", {}),
    ]:
        res = ctl.execute(validate(name, args))
        assert res["ok"] and res["started"] == name
        assert ctl.wait(30).state.value == "SUCCEEDED"
    started = [e["action"] for e in ctl.log.find("action.started")]
    assert started == ["greet", "wave", "raise_hand", "lower_hands"]


def test_queries(ctl):
    s = ctl.execute(validate("get_status"))["status"]
    assert s["robot"] == "g1_sim" and s["simulation_only"] is True and s["busy"] is False
    rows = ctl.execute(validate("get_joints", {"filter": "right_elbow"}))["joints"]
    assert len(rows) == 1 and rows[0]["index"] == 25 and rows[0]["upper"] == pytest.approx(2.094)
    assert len(ctl.joints()) == 29


def test_cancel_and_busy():
    c = RobotController(realtime=True, log=EventLog())  # realtime so we can cancel mid-motion
    assert c.execute(validate("wave", {"times": 3}))["ok"]
    assert c.execute(validate("raise_hand"))["error"].startswith("busy")
    threading.Event().wait(0.5)
    assert c.execute(validate("cancel"))["cancelled"] is True
    o = c.wait(10)
    assert o.state.value == "CANCELLED"
    assert c.execute(validate("cancel"))["cancelled"] is False  # nothing left to cancel
    names = [e["event"] for e in c.log.events]
    assert (
        names.index("action.started")
        < names.index("action.cancel_requested")
        < names.index("action.finished")
    )


def test_practice1_rejection_surfaces(ctl, monkeypatch):
    # registry allows it, but practice 1's trajectory validation still guards motion limits
    monkeypatch.setattr(ctl.adapter, "max_joint_speed", 0.1)
    res = ctl.execute(validate("greet"))
    assert not res["ok"] and "peak speed" in res["error"]
    assert ctl.log.find("action.rejected")


def test_structured_log_file(tmp_path):
    import json

    log = EventLog(tmp_path / "a.jsonl")
    log.event("x", a=1)
    with log.timer("t", k="v"):
        pass
    rows = [json.loads(line) for line in (tmp_path / "a.jsonl").read_text().splitlines()]
    assert rows[0]["event"] == "x" and rows[1]["event"] == "t" and "duration_ms" in rows[1]


# ------------------------------------------------------------------ text UI
def test_parse_command():
    assert parse_command("/wave 2 left") == ("wave", {"times": "2", "arm": "left"})
    assert parse_command("/raise arm=left") == ("raise_hand", {"arm": "left"})
    with pytest.raises(ActionValidationError):
        parse_command("/fly")
    with pytest.raises(ActionValidationError):
        parse_command("/lower now")


def test_text_ui_session(ctl):
    out: list[str] = []
    ui = TextUI(ctl, out=out.append)
    for line in ["/status", "/joints elbow", "/wave 1", "/wait", "/wave 9", "/fly", "hi"]:
        assert ui.handle(line)
    text = "\n".join(out)
    assert "robot=g1_sim" in text and "left_elbow_joint" in text and "▶ wave" in text
    assert "SUCCEEDED" in text and "above 5" in text and "unknown command" in text
    assert "no brain" in text
    assert ui.handle("/quit") is False
