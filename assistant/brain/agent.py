"""Brain: user text → reply + validated robot actions.

    brain = Brain(controller, llm=llm_from_env())   # llm=None → offline rules only
    reply = brain.respond("please wave twice with your left hand")
    reply.text, reply.actions, reply.source          # "llm" | "rules" | "rules-fallback"

LLM path (tool calling): send history + tools → for each tool_use: VALIDATE with the registry →
execute on the RobotController → send tool_result back → repeat (max `max_rounds`) until the
model answers in text. Any LLM error/timeout → the offline rules answer instead (logged).
Every action, from either path, goes through `registry.validate` before execution.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field

from ..log import EventLog
from ..registry import ActionValidationError, tool_schemas, validate
from . import rules
from .llm import AnthropicLLM, LLMError
from .memory import Memory
from .persona import system_prompt


@dataclass
class Reply:
    text: str
    actions: list[dict] = field(default_factory=list)  # [{"name", "args", "result"}]
    source: str = "rules"
    latency_ms: float = 0.0
    pending: list = field(default_factory=list)  # validated gestures to start later (voice sync)


class Brain:
    def __init__(
        self,
        controller,
        llm: AnthropicLLM | None = None,
        log: EventLog | None = None,
        memory: Memory | None = None,
        max_rounds: int = 3,
        defer_gestures: bool = False,
    ):
        self.controller = controller
        self.llm = llm
        self.log = log or getattr(controller, "log", None) or EventLog()
        self.memory = memory or Memory()
        self.max_rounds = max_rounds
        self.tools = tool_schemas()
        # Voice mode: validate gestures now, but let the caller start them when speech starts.
        self.defer_gestures = defer_gestures
        self._pending: list = []

    @property
    def mode(self) -> str:
        return "llm" if self.llm else "rules"

    # -------------------------------------------------------------- actions
    def run_action(self, name: str, args: dict, origin: str) -> dict:
        """Validate, then execute. Returns {"ok": ...} (never raises for bad requests)."""
        try:
            call = validate(name, args)
        except ActionValidationError as e:
            self.log.event("action.invalid", origin=origin, action=name, args=args, error=str(e))
            return {"ok": False, "error": f"not allowed: {e}"}
        self.log.event("action.requested", origin=origin, action=name, args=call.args)
        if self.defer_gestures and call.spec.kind == "gesture":
            if self.controller.busy or self._pending:
                return {"ok": False, "error": "busy: one movement at a time"}
            self._pending.append(call)
            return {"ok": True, "scheduled": name, "note": "starts together with my speech"}
        return self.controller.execute(call)

    # ------------------------------------------------------------------ main
    def respond(self, text: str) -> Reply:
        t0 = time.perf_counter()
        self.memory.add("user", text)
        self._pending = []
        reply = None
        if self.llm:
            try:
                reply = self._respond_llm()
            except LLMError as e:
                self.log.event("llm.fallback", error=str(e)[:200])
        if reply is None:
            reply = self._respond_rules(text, fallback=self.llm is not None)
        reply.latency_ms = round((time.perf_counter() - t0) * 1000, 1)
        reply.pending = self._pending
        self._pending = []
        self.memory.add("assistant", reply.text)
        self.log.event(
            "brain.reply",
            source=reply.source,
            latency_ms=reply.latency_ms,
            text=reply.text,
            actions=[a["name"] for a in reply.actions],
        )
        return reply

    def _respond_rules(self, text: str, fallback: bool) -> Reply:
        p = rules.plan(text, self.memory.facts.get("user_name"))
        actions = []
        text_out = p.text
        for name, args in p.calls:
            res = self.run_action(name, args, origin="rules")
            actions.append({"name": name, "args": args, "result": res})
            if not res.get("ok"):
                text_out = f"Sorry, I can't do that ({res['error'].removeprefix('not allowed: ')})."
            elif name == "cancel" and not res.get("cancelled"):
                text_out = "I'm not moving right now."
        return Reply(text_out, actions, "rules-fallback" if fallback else "rules")

    def _respond_llm(self) -> Reply:
        messages = self.memory.messages()
        actions: list[dict] = []
        for _ in range(self.max_rounds):
            with self.log.timer("llm.call", model=self.llm.model):
                resp = self.llm.complete(system_prompt(self.memory.notes()), messages, self.tools)
            if not resp.tool_calls:
                return Reply(resp.text or "Okay.", actions, "llm")
            messages = messages + [{"role": "assistant", "content": resp.content}]
            results = []
            for tc in resp.tool_calls:
                res = self.run_action(tc.name, tc.input, origin="llm")
                actions.append({"name": tc.name, "args": tc.input, "result": res})
                results.append(
                    {
                        "type": "tool_result",
                        "tool_use_id": tc.id,
                        "content": json.dumps(res, default=str)[:4000],
                        "is_error": not res.get("ok", False),
                    }
                )
            messages = messages + [{"role": "user", "content": results}]
        # Out of rounds: say something sensible rather than loop forever.
        return Reply("Done.", actions, "llm")
