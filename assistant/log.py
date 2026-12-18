"""Structured logging: one JSON object per line, plus an in-memory copy for tests and summaries.

log = EventLog("logs/assistant.jsonl")
log.event("action.started", action="greet", action_id=3)
with log.timer("llm.call") as t: ...        # adds {"duration_ms": ...}
"""

from __future__ import annotations

import json
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Any


class EventLog:
    def __init__(self, path: Path | str | None = None, echo: bool = False):
        self.path = Path(path) if path else None
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
        self.echo = echo
        self.events: list[dict[str, Any]] = []
        self._lock = threading.Lock()
        self._t0 = time.perf_counter()

    def event(self, name: str, **fields: Any) -> dict[str, Any]:
        rec = {
            "ts": round(time.time(), 3),
            "t_ms": round((time.perf_counter() - self._t0) * 1000, 1),
            "event": name,
            **fields,
        }
        line = json.dumps(rec, default=str)
        with self._lock:
            self.events.append(rec)
            if self.path:
                with self.path.open("a") as f:
                    f.write(line + "\n")
        if self.echo:
            print(f"  [log] {line}")
        return rec

    @contextmanager
    def timer(self, name: str, **fields: Any):
        """Log `name` with duration_ms when the block ends (also on error, with error=...)."""
        start = time.perf_counter()
        extra: dict[str, Any] = {}
        try:
            yield extra
        except Exception as e:
            extra["error"] = repr(e)[:200]
            raise
        finally:
            self.event(
                name, duration_ms=round((time.perf_counter() - start) * 1000, 1), **fields, **extra
            )

    def find(self, name: str) -> list[dict[str, Any]]:
        with self._lock:
            return [e for e in self.events if e["event"] == name]
