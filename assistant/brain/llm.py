"""LLM client with structured tool calling (Anthropic Messages API over httpx).

Only used when ANTHROPIC_API_KEY is set (env or .env, read via robotics.config). Otherwise the
assistant runs on the offline rule-based brain. The robot never trusts the model: every tool
call it returns is validated against the action registry before anything moves.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field

import httpx

API_URL = "https://api.anthropic.com/v1/messages"
DEFAULT_MODEL = os.environ.get("ASSISTANT_LLM_MODEL", "claude-haiku-5-5")  # fast for voice


class LLMError(RuntimeError):
    """Any failure to get a usable answer (network, timeout, HTTP error, bad payload)."""


@dataclass
class ToolCall:
    id: str
    name: str
    input: dict


@dataclass
class LLMResponse:
    text: str
    tool_calls: list[ToolCall] = field(default_factory=list)
    stop_reason: str = ""
    content: list[dict] = field(default_factory=list)  # raw assistant content blocks


class AnthropicLLM:
    def __init__(
        self,
        api_key: str,
        model: str = DEFAULT_MODEL,
        timeout_s: float = 10.0,
        max_tokens: int = 300,
        transport: httpx.BaseTransport | None = None,  # tests inject httpx.MockTransport
    ):
        if not api_key:
            raise LLMError("no API key")
        self.model, self.max_tokens = model, max_tokens
        self._client = httpx.Client(
            timeout=timeout_s,
            transport=transport,
            headers={
                "x-api-key": api_key,
                "anthropic-version": "2023-06-01",
                "content-type": "application/json",
            },
        )

    def complete(self, system: str, messages: list[dict], tools: list[dict]) -> LLMResponse:
        body = {
            "model": self.model,
            "max_tokens": self.max_tokens,
            "system": system,
            "messages": messages,
            "tools": tools,
        }
        try:
            r = self._client.post(API_URL, json=body)
        except httpx.HTTPError as e:
            raise LLMError(f"request failed: {e!r}") from e
        if r.status_code != 200:
            raise LLMError(f"HTTP {r.status_code}: {r.text[:200]}")
        try:
            data = r.json()
            content = data["content"]
            text = " ".join(b["text"] for b in content if b.get("type") == "text").strip()
            calls = [
                ToolCall(b["id"], b["name"], b.get("input") or {})
                for b in content
                if b.get("type") == "tool_use"
            ]
            return LLMResponse(text, calls, data.get("stop_reason", ""), content)
        except (ValueError, KeyError, TypeError) as e:
            raise LLMError(f"unexpected response: {e!r}") from e


def llm_from_env(**kw) -> AnthropicLLM | None:
    """AnthropicLLM if a key is configured (env / .env), else None (→ offline brain)."""
    from robotics.config import get_settings

    key = get_settings().anthropic_api_key
    secret = key.get_secret_value() if key else os.environ.get("ANTHROPIC_API_KEY", "")
    return AnthropicLLM(secret, **kw) if secret else None
