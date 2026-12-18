# Hackathon update: Multimodal Humanoid AI Assistant ("Nova")

_2026-12-17 · Apple M4 / macOS · everything runs in **simulation**; no robot, no robot network,
no physical motor commands._ Code: [`assistant/`](../assistant) · Tests: `tests/test_assistant_phase*.py` (79).

## 1. Run it

```bash
cd ~/Downloads/robotics
scripts/fetch_vision_models.sh                 # once: 230 KB face model + 1.1 MB test photo (gitignored)

uv run python -m assistant                      # text chat + /commands (interactive)
uv run python -m assistant demo                 # end-to-end demo, ~36 s (add --tts say for real voice)
uv run python -m assistant demo --fast          # no realtime pacing (~21 s; the voice script still
                                                #  waits in real time, and /cancel arrives after the wave ends)
uv run python -m assistant vision               # prerecorded frames → detections → gestures
uv run python -m assistant vision --camera 0 --frames 100   # webcam (macOS Camera permission)
uv run python -m assistant voice [--tts say]    # scripted streaming STT → speech + gestures + barge-in
uv run python -m assistant --say "hi I'm Sam" --say "wave twice"   # scripted text, no prompt
uv run pytest tests/test_assistant_phase*.py    # 79 tests (~70 s)
```
Add `--offline` to any command to force the rule-based brain. With `ANTHROPIC_API_KEY` in `.env`
(gitignored) the LLM brain is used automatically (model `claude-haiku-5-5`, override with
`ASSISTANT_LLM_MODEL`). Logs: `logs/assistant-YYYYMMDD.jsonl` (one JSON event per line).

Interactive commands: `/greet [arm]` · `/wave [times] [arm]` · `/raise [arm]` · `/lower` ·
`/status` · `/joints [filter]` · `/cancel` · `/wait` · `/help` · `/quit` · or plain English.

## 2. Architecture

```
  keyboard ─┐   webcam/images ─► vision/detect ─► vision/reactions ─┐
            │   (YuNet faces, HSV colour blobs)   (on appear, cooldown) │
  scripted/ │                                                       │ origin="vision"
  mic STT ──┴► voice/session ──► brain/agent (LLM tools │ rules) ◄──┘
   (stream)      │ barge-in        │ persona · memory
                 │                 ▼
                 │        registry.validate  ◄── the ONLY allowed actions (7)
                 │                 ▼
                 ├─ voice/tts ◄─► robot.RobotController ── background thread, watchdog, recovery
                 │   (say | sim)   │ (speech-synced start in voice mode)
                 │                 ▼
                 │      practice1 ActionExecutor → trajectory validation (limits, speed)
                 │                 ▼
                 └────────► G1SimAdapter → MuJoCo G1 (fixed base, PD + gravity comp)
  log.EventLog ◄── every component (JSON lines)
```

| Phase | Files | Responsibility |
|---|---|---|
| 1 Robot control | `registry.py`, `robot.py`, `textui.py`, `log.py` | allowed actions + validation; background gesture execution, cancel, queries; text UI; structured log |
| 2 Intelligence | `brain/persona.py`, `brain/memory.py`, `brain/llm.py`, `brain/rules.py`, `brain/agent.py` | persona prompt; last 8 turns + user name; Anthropic tool calling (httpx); offline intents; validate → execute, LLM→rules fallback |
| 3 Vision | `vision/detect.py`, `vision/sources.py`, `vision/reactions.py`, `vision/make_samples.py`, `vision/run.py` | faces→person, colour objects with positions; webcam/images; observation→gesture rules |
| 4 Voice | `voice/stt.py`, `voice/tts.py`, `voice/session.py`, `voice/run.py` | streaming STT interface (scripted engine); `say`/sim TTS; speech–gesture sync, barge-in, latency |
| 5 Integration | `__main__.py`, `demo.py` | one entry point, shared components, end-to-end demo |

Reused, not duplicated: Practice 1 `ActionExecutor`, `G1SimAdapter`, gestures, trajectory
validation, `status_dict`; `robotics.config` settings (API key, sim-only mode).

## 3. Verified results (this machine)

| Check | Result |
|---|---|
| Unit/integration tests | **79 assistant tests pass**; full repo **265 pass** (78 s) |
| Text control | greet / wave / raise / lower / status / joints work; `/cancel` stops a wave at 1.8 s (safe hold); busy → second gesture refused; bad args rejected before motion |
| Brain (offline rules) | reply in **< 4 ms**; remembers name ("Hi Sam!"); "wave 9 times" → validation rejects |
| Brain (LLM) | tool-calling loop verified against a **mocked** Anthropic API: request format, tool_result echo, hallucinated tool (`walk`) and out-of-range args rejected, HTTP 401/500, timeout, network error, malformed body → rules fallback. **No live call made (no API key on this machine).** |
| Vision | YuNet: 11/11 faces in the sample photo, **4 ms** at 640 px; prerecorded sequence → person left ⇒ greet with **left** arm; red ball ⇒ raise hand; blue cup reported "right (x=0.84)"; busy ⇒ reaction skipped (logged) |
| Voice (sim TTS) | brain 1.4 ms (median), first audio 1.6 ms after final transcript, **gesture starts 1.4 ms after speech**, barge-in stops speech + cancels gesture in **0.5 ms** |
| Voice (macOS `say`) | renders and interrupts (1.3 ms) correctly; **start-up ≈ 0.87 s per `say` call** (measured) |
| Recovery | FAILED action → sim reset, robot usable again; wall-clock watchdog cancels an overrunning action; bad vision frame skipped; TTS failure → silent TTS |
| End-to-end demo | 36 s: 9 SUCCEEDED, 2 CANCELLED (intended), 1 validation rejection, 2 vision reactions, 4 voice turns |

## 4. Design decisions

1. **One allowed-action registry** (`registry.py`) is the single gate for keyboard, LLM, vision and
   voice. Strict typing/ranges/enums, no extra args. Practice 1 then re-checks joint limits and
   speeds, so there are two independent layers before anything moves.
2. **The LLM proposes, the code disposes.** Tool calls are validated; errors go back to the model
   as `tool_result` with `is_error`. Max 3 rounds per turn. Any LLM failure → offline rules, so the
   demo never depends on Wi-Fi or an API key.
3. **Gestures run in a background thread** so cancel, voice barge-in and vision stay responsive.
   One gesture at a time: new requests while busy are refused, not queued (predictable for demos).
4. **Speech–gesture sync by deferral:** in voice mode the brain validates the gesture but the
   session starts it when the first audio starts (otherwise an LLM's 2nd round-trip would make the
   robot move ~1 s before speaking).
5. **No big models:** faces via a 230 KB YuNet ONNX; "objects" are colour blobs (no download).
   OpenCV 5.1 dropped the built-in HOG people detector and Haar cascades (verified), so YuNet is the
   lightest real detector available.
6. **Simulated time for action timeouts + wall-clock watchdog** for stalls; structured JSON logs
   for every request, rejection, phase, result, latency and recovery.
7. **httpx instead of an SDK** (already a dependency): no new packages were installed.

## 5. Limitations and blockers

- **No live LLM test**: no API key here. Add `ANTHROPIC_API_KEY=…` to `.env` and run
  `uv run python -m assistant`. The request format follows the Messages API, but it's unverified live.
- **Speech-to-text is emulated** (`ScriptedSTT`: realistic partial/final streaming from text). Real
  engines checked: Vosk has **no macOS wheel** on PyPI; faster-whisper needs ~75 MB model + ~60 MB
  deps (not downloaded: needs your OK); Apple Speech needs an interactive permission prompt. Any of
  these plugs into `voice/stt.py` (`stream()` → `TranscriptEvent`s).
- **TTS latency**: macOS `say` takes ~0.87 s to start each call, so in `--tts say` mode the gesture
  may start up to ~0.9 s before audio is heard. Mitigation: one `say` call per reply.
  Audio-onset timing wasn't measured (no audio loopback).
- **Webcam not exercised here** (needs Camera permission for the terminal); camera code is tested
  with a fake `VideoCapture`. The prerecorded path is verified.
- **"Person" = visible face.** Backs, far-away people and masks aren't detected. "Objects" =
  saturated red/green/blue/yellow blobs only.
- **Robot**: fixed-base G1 (no balance/walking); gestures are upper-body only; high-level Unitree
  services (`LocoClient.WaveHand`, `G1ArmActionClient`) aren't available in simulation.
- Conversation memory is in RAM only (cleared on restart), by design for privacy.
