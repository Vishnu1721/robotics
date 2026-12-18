"""Phase 2: persona, memory, offline rules, LLM tool calling (mocked HTTP), validation, fallback."""

import json

import httpx
import pytest

pytest.importorskip("mujoco")

from assistant.brain import rules
from assistant.brain.agent import Brain
from assistant.brain.llm import API_URL, AnthropicLLM, LLMError
from assistant.brain.memory import Memory
from assistant.brain.persona import system_prompt
from assistant.log import EventLog
from assistant.robot import RobotController


@pytest.fixture
def ctl():
    c = RobotController(realtime=False, log=EventLog())
    yield c
    c.close()


# ------------------------------------------------------------------- rules
@pytest.mark.parametrize(
    ("text", "calls"),
    [
        ("hello there", [("greet", {})]),
        ("Hey, greet me with your left hand", [("greet", {"arm": "left"})]),
        ("wave three times", [("wave", {"times": 3})]),
        ("please wave 2 times with the left arm", [("wave", {"arm": "left", "times": 2})]),
        ("can you wave", [("wave", {})]),
        ("raise your hand", [("raise_hand", {})]),
        ("hands up!", [("raise_hand", {})]),
        ("put your arms down", [("lower_hands", {})]),
        ("STOP", [("cancel", {})]),
        ("what are you doing", [("get_status", {})]),
        ("show joints", [("get_joints", {"filter": "shoulder"})]),
        ("please dance", []),
        ("asdfgh", []),
    ],
)
def test_rule_intents(text, calls):
    assert rules.plan(text).calls == calls


def test_stop_wins_over_other_intents():
    assert rules.plan("stop waving").calls == [("cancel", {})]


# ------------------------------------------------------------------ memory
def test_memory_learns_name_and_bounds_history():
    m = Memory(max_turns=2)
    m.add("user", "Hi, my name is Priya")
    assert m.facts == {"user_name": "Priya"}
    m.add("user", "I am going home")  # lower-case word is not a name
    assert m.facts["user_name"] == "Priya"
    for i in range(6):
        m.add("assistant" if i % 2 else "user", f"t{i}")
    assert len(m.turns) == 4 and m.messages()[0]["role"] == "user"
    assert "Priya" in system_prompt(m.notes())


# --------------------------------------------------------- offline brain
def test_offline_brain_executes_validated_actions(ctl):
    b = Brain(ctl)
    r = b.respond("Hi, I'm Sam")
    assert r.source == "rules" and "Sam" in r.text
    assert r.actions[0]["result"]["started"] == "greet"
    assert ctl.wait(30).state.value == "SUCCEEDED"
    r = b.respond("wave 7 times")
    assert not r.actions[0]["result"]["ok"] and "above 5" in r.text
    assert ctl.log.find("action.invalid")
    assert b.respond("stop").text == "I'm not moving right now."


# ------------------------------------------------------- LLM (mocked API)
def _api(responses: list, seen: list):
    """httpx MockTransport that replays canned Anthropic responses and records requests."""
    it = iter(responses)

    def handler(request: httpx.Request) -> httpx.Response:
        seen.append(json.loads(request.content))
        assert str(request.url) == API_URL
        assert request.headers["x-api-key"] == "test-key"
        assert request.headers["anthropic-version"] == "2023-06-01"
        item = next(it)
        if isinstance(item, Exception):
            raise item
        status, body = item
        return httpx.Response(status, json=body)

    return httpx.MockTransport(handler)


def tool_use(tid, name, inp, text=""):
    content = ([{"type": "text", "text": text}] if text else []) + [
        {"type": "tool_use", "id": tid, "name": name, "input": inp}
    ]
    return 200, {"content": content, "stop_reason": "tool_use"}


def final(text):
    return 200, {"content": [{"type": "text", "text": text}], "stop_reason": "end_turn"}


def test_llm_tool_calling_loop(ctl):
    seen = []
    llm = AnthropicLLM(
        "test-key",
        model="m",
        transport=_api(
            [tool_use("t1", "wave", {"times": 2, "arm": "left"}, "Sure!"), final("Waving now!")],
            seen,
        ),
    )
    r = Brain(ctl, llm=llm).respond("wave twice with your left hand")
    assert r.source == "llm" and r.text == "Waving now!"
    assert r.actions[0]["name"] == "wave" and r.actions[0]["result"]["ok"]
    # request 1: system persona + tools + history
    assert seen[0]["model"] == "m" and "Nova" in seen[0]["system"]
    assert {t["name"] for t in seen[0]["tools"]} >= {"wave", "cancel"}
    assert seen[0]["messages"] == [{"role": "user", "content": "wave twice with your left hand"}]
    # request 2: assistant tool_use echoed back + tool_result for t1
    assert seen[1]["messages"][1]["role"] == "assistant"
    tr = seen[1]["messages"][2]["content"][0]
    assert tr["type"] == "tool_result" and tr["tool_use_id"] == "t1" and tr["is_error"] is False
    assert ctl.wait(30).state.value == "SUCCEEDED"


@pytest.mark.parametrize(
    ("name", "inp", "err"),
    [
        ("walk", {"steps": 3}, "not allowed"),
        ("wave", {"times": 50}, "above 5"),
        ("greet", {"arm": "tail"}, "one of"),
    ],
)
def test_llm_hallucinated_or_invalid_tool_is_rejected(ctl, name, inp, err):
    seen = []
    llm = AnthropicLLM(
        "test-key", transport=_api([tool_use("t1", name, inp), final("Sorry, I can't.")], seen)
    )
    r = Brain(ctl, llm=llm).respond("do something")
    assert r.actions[0]["result"]["ok"] is False and err in r.actions[0]["result"]["error"]
    assert seen[1]["messages"][2]["content"][0]["is_error"] is True
    assert ctl.last_outcome is None  # nothing moved
    assert ctl.log.find("action.invalid")


@pytest.mark.parametrize(
    "failure",
    [
        (500, {"error": "overloaded"}),
        (401, {"error": "bad key"}),
        httpx.ConnectError("no network"),
        httpx.ReadTimeout("slow"),
        (200, {"nonsense": 1}),
    ],
)
def test_llm_failure_falls_back_to_rules(ctl, failure):
    llm = AnthropicLLM("test-key", transport=_api([failure], []))
    r = Brain(ctl, llm=llm).respond("raise your hand")
    assert r.source == "rules-fallback"
    assert r.actions[0]["result"]["started"] == "raise_hand"
    assert ctl.log.find("llm.fallback")


def test_llm_round_limit(ctl):
    llm = AnthropicLLM(
        "test-key", transport=_api([tool_use(f"t{i}", "get_status", {}) for i in range(3)], [])
    )
    r = Brain(ctl, llm=llm, max_rounds=3).respond("status?")
    assert r.text == "Done." and len(r.actions) == 3


def test_llm_requires_key():
    with pytest.raises(LLMError):
        AnthropicLLM("")
