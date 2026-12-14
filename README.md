# robotics: RB Labs humanoid hackathon prep

Environment-only workspace for the RB Labs humanoid robotics hackathon.
**Simulation-only.** Nothing here connects to a physical robot or sends motor commands.

- Host: macOS arm64 (Apple Silicon), Python **3.11** via `uv` (project-local `.venv`).
- Linux-only pieces (ROS 2 Jazzy, Unitree C++ SDK, LimX SDK, AgiBot AimRT) are planned for
  Ubuntu containers. See [`docs/COMPATIBILITY.md`](docs/COMPATIBILITY.md).

## Layout

| Path | Contents |
|---|---|
| `src/robotics/` | Project package (currently only sim-only settings) |
| `sdk/` | Vendor SDK clones (gitignored; pinned in `sdk/versions.tsv`) |
| `simulation/` | Sim configs (e.g. `cyclonedds_lo0.xml`, loopback-only DDS) |
| `practice/` | Scratch exercises |
| `tests/` | pytest suite |
| `docs/` | Compatibility plan and notes |
| `models/` | Local model weights (gitignored) |
| `scripts/` | `verify_env.py`, `fetch_sdks.sh`, `build_cyclonedds.sh` |

## Setup from scratch

```bash
cd ~/Downloads/robotics
df -h ~                                   # check free space first (~1.5 GB needed)
scripts/fetch_sdks.sh                     # vendor SDKs at pinned commits (~0.8 GB)
scripts/build_cyclonedds.sh               # CycloneDDS C 0.10.2 → .local/cyclonedds
export CYCLONEDDS_HOME="$PWD/.local/cyclonedds"
uv sync --extra sim --extra unitree       # core + dev + sim + Unitree SDK
cp .env.example .env                      # fill locally; never commit
uv run python scripts/verify_env.py --json logs/verify_report.json
uv run pytest
```

> `uv sync` removes extras you don't list. Always pass the same `--extra` flags
> (or `--all-extras`).

## Dependency groups

| Group | Install | Contents |
|---|---|---|
| core | always | numpy, scipy, anyio, httpx, websockets, tenacity, pydantic(+settings), python-dotenv |
| `dev` (group) | default | pytest, pytest-asyncio, pytest-cov, ruff |
| `sim` | `--extra sim` | mujoco |
| `unitree` | `--extra unitree` | unitree-sdk2py (editable, from `sdk/`), cyclonedds==0.10.2 |
| `vision` | `--extra vision` | opencv-python, pillow |
| `voice` | `--extra voice` | sounddevice, soundfile |

All extras resolve together in `uv.lock`.

## Safety rules (simulation-only)

- `ROBOT_MODE` must be `sim`; `robotics.config.Settings` rejects anything else.
- DDS domain **1** only (Unitree sim). Domain 0 (real robots) is rejected.
- Export `CYCLONEDDS_URI=file://$PWD/simulation/cyclonedds_lo0.xml` so DDS stays on loopback.
- No application features yet. Finish environment verification first.

## Secrets

API keys go in `.env` only (gitignored). `.env.example` holds blank placeholders.
`scripts/verify_env.py` scans every committable file for key-like strings.
