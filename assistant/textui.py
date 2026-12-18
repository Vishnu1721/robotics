"""Interactive text interface.

    /greet [arm]          /wave [times] [arm]      /raise [arm]       /lower
    /status               /joints [filter]         /cancel            /wait
    /help                 /quit
    anything else         → the assistant's brain (Phase 2), e.g. "please wave three times"

Slash commands map 1:1 to registry actions; arguments are positional in registry order or
key=value (e.g. `/wave 2 left`, `/wave times=2 arm=left`). Everything is validated first.
"""

from __future__ import annotations

import json
import shlex
import sys
from typing import Any

from .registry import REGISTRY, ActionValidationError, validate

ALIASES = {
    "greet": "greet",
    "wave": "wave",
    "raise": "raise_hand",
    "raise_hand": "raise_hand",
    "lower": "lower_hands",
    "lower_hands": "lower_hands",
    "status": "get_status",
    "joints": "get_joints",
    "cancel": "cancel",
    "stop": "cancel",
}


def parse_command(line: str) -> tuple[str, dict]:
    """'/wave 2 left' → ('wave', {'times': '2', 'arm': 'left'}). Values are validated later."""
    parts = shlex.split(line.lstrip("/"))
    if not parts:
        raise ActionValidationError("empty command")
    name = ALIASES.get(parts[0].lower())
    if name is None:
        raise ActionValidationError(f"unknown command /{parts[0]} (try /help)")
    params = [p.name for p in REGISTRY[name].params]
    args: dict[str, Any] = {}
    pos = 0
    for tok in parts[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            args[k] = v
        else:
            if pos >= len(params):
                raise ActionValidationError(f"/{parts[0]}: too many arguments")
            args[params[pos]] = tok
            pos += 1
    return name, args


def fmt_result(name: str, res: dict) -> str:
    if not res.get("ok"):
        return f"✗ {res.get('error')}"
    if "joints" in res:
        rows = res["joints"]
        lines = [
            f"{'idx':>3} {'joint':<28} {'pos rad':>8} {'vel rad/s':>9} {'lower':>7} {'upper':>7}"
        ]
        for j in rows:
            lines.append(
                f"{j.get('index', ''):>3} {j['name']:<28} {j['position_rad']:>8.3f} "
                f"{j['velocity_rad_s']:>9.3f} {j['lower']:>7.2f} {j['upper']:>7.2f}"
            )
        lines.append(f"{len(rows)} joints")
        return "\n".join(lines)
    if "status" in res:
        s = res["status"]
        last = s.get("last_action") or {}
        return (
            f"robot={s['robot']} busy={s['busy']} sim_time={s['sim_time_s']}s "
            f"last={last.get('name')}:{last.get('state')} faults={s['faults'] or 'none'}"
        )
    if "started" in res:
        return f"▶ {res['started']} (#{res['action_id']}, ~{res['duration_s']} s)"
    if "cancelled" in res:
        return (
            "⏹ cancelling (robot will hold its position)"
            if res["cancelled"]
            else "nothing to cancel"
        )
    return json.dumps(res)


class TextUI:
    def __init__(self, controller, brain=None, out=print):
        self.c = controller
        self.brain = brain
        self.out = out

    def handle(self, line: str) -> bool:
        """Process one input line. Returns False when the user wants to quit."""
        line = line.strip()
        if not line:
            return True
        if line in ("/quit", "/exit", "quit", "exit"):
            return False
        if line == "/help":
            self.out(__doc__.split("\n\n")[1])
            return True
        if line == "/wait":
            o = self.c.wait()
            self.out(f"done: {o.state.value} {o.message}" if o else "nothing ran yet")
            return True
        if line.startswith("/"):
            try:
                name, args = parse_command(line)
                call = validate(name, args)
            except ActionValidationError as e:
                self.out(f"✗ rejected: {e}")
                return True
            self.out(fmt_result(name, self.c.execute(call)))
            return True
        if self.brain is None:
            self.out("(no brain loaded: use /commands, or start with the brain enabled)")
            return True
        reply = self.brain.respond(line)
        self.out(f"🤖 {reply.text}")
        for r in reply.actions:
            self.out(f"   {fmt_result(r['name'], r['result'])}")
        return True

    def loop(self) -> None:
        self.out("Humanoid assistant (simulation only). /help for commands, /quit to exit.")
        while True:
            try:
                line = input("you> ")
            except (EOFError, KeyboardInterrupt):
                self.out("")
                break
            try:
                if not self.handle(line):
                    break
            except KeyboardInterrupt:
                self.c.cancel("Ctrl+C")
        self.c.close()


def print_event(name: str, data: dict) -> None:
    """Asynchronous robot events → one short line (phase changes, results)."""
    if name == "action.phase":
        msg = f"   … {data['phase']}"
    elif name == "action.finished":
        msg = f"   ■ #{data['action_id']} {data['action']}: {data['state']} ({data['elapsed_s']} s)"
    elif name == "action.cancel_requested":
        msg = f"   ⏹ cancel #{data['action_id']}"
    else:
        return
    print(msg, file=sys.stdout, flush=True)
