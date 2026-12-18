# robotics: RB Labs humanoid hackathon prep

Environment-only workspace for the RB Labs humanoid robotics hackathon.
**Simulation-only.** Nothing here connects to a physical robot or sends motor commands.

- Host: macOS arm64 (Apple Silicon), Python **3.11** via `uv` (project-local `.venv`).
- Linux-only pieces (ROS 2, Unitree C++ SDK) run in two Ubuntu containers: **`rbl-humble`**
  (22.04 + Humble, Unitree's recommended distro) and `rbl-jazzy` (24.04 + Jazzy).
- **Main project:** Multimodal Humanoid AI Assistant in `assistant/`: `uv run python -m assistant demo`.
  See [`docs/HACKATHON_UPDATE.md`](docs/HACKATHON_UPDATE.md).
- **Hackathon day:** start with [`docs/HACKATHON_SETUP.md`](docs/HACKATHON_SETUP.md) and
  `scripts/hackathon.sh` (check · up · verify · selftest · sim · test · shell).

## Layout

| Path | Contents |
|---|---|
| `assistant/` | Multimodal assistant: registry, robot control, brain (LLM/rules), vision, voice, demo |
| `src/robotics/` | Project package: sim-only settings, `unitree_compat` (macOS shims + safe DDS init) |
| `sdk/` | Vendor SDK clones (gitignored; pinned in `sdk/versions.tsv`) |
| `simulation/` | Sim configs (e.g. `cyclonedds_lo0.xml`, loopback-only DDS) |
| `practice/` | Exercises. Chapter 1: [`docs/chapter1.md`](docs/chapter1.md) · Practice 1 (G1 sim, RobotAdapter, gestures, actions): [`docs/practice1.md`](docs/practice1.md) |
| `tests/` | pytest suite |
| `docs/` | Compatibility plan and notes |
| `models/` | Local model weights (gitignored) |
| `scripts/` | `hackathon.sh` (entry point), `rosdev.sh` (containers), `verify_env.py`, `sim_bridge_check.py`, `fetch_sdks.sh`, `build_cyclonedds.sh`, `jazzy.sh` (alias) |
| `docker/` | `compose.yaml`, `humble/` + `jazzy/` Dockerfiles, `common/` (DDS config, env, build script, self-test, interop probe, yaml-cpp shim) |

## Setup from scratch

```bash
cd ~/Downloads/robotics
df -h ~                                   # check free space first (~1.5 GB needed)
scripts/fetch_sdks.sh                     # vendor SDKs at pinned commits (~0.8 GB)
scripts/build_cyclonedds.sh               # CycloneDDS C 0.10.2 → .local/cyclonedds
export CYCLONEDDS_HOME="$PWD/.local/cyclonedds"
uv sync --extra sim --extra unitree --extra viz   # core + dev + sim + Unitree SDK + plots
cp .env.example .env                      # fill locally; never commit
uv run python scripts/verify_env.py --json logs/verify_report.json   # includes container checks
uv run pytest
```

`verify_env.py` flags: `--no-container` (macOS only), `--no-selftest` (skip the ~30 s ROS 2 test).

> `uv sync` removes extras you don't list. Always pass the same `--extra` flags
> (or `--all-extras`).

## ROS 2 containers (`rbl-humble`, `rbl-jazzy`)

Ubuntu + ROS 2 (arm64) with Cyclone DDS, the Unitree C++ SDK and `unitree_ros2` messages.
Both run with **no network except loopback** (`network_mode: none`), so they can't reach any robot.
The repo is mounted **read-only** at `/ws`; build outputs persist in the Docker volumes
`rbl_humble_opt` / `rbl_jazzy_opt` at `/opt/rbl`.

| Container | Base | Why |
|---|---|---|
| `rbl-humble` | Ubuntu 22.04.5 + Humble | Unitree's recommended distro; LimX/AgiBot ROS 2 tooling targets Humble |
| `rbl-jazzy` | Ubuntu 24.04.5 + Jazzy | Newer distro; issues documented in `docs/COMPATIBILITY.md` (J1–J8) |

```bash
# First time (≈1.3–1.6 GB per image; refuses if < 6 GiB free)
scripts/hackathon.sh build humble        # image + up + build-ws (also: build jazzy)

# Daily use
scripts/hackathon.sh up [humble|jazzy|all]
scripts/hackathon.sh selftest [humble|jazzy|all]   # topics/services/actions/pub-sub + DDS interop
scripts/hackathon.sh shell [humble|jazzy]          # bash with ROS + Unitree env sourced
scripts/rosdev.sh humble exec 'ros2 interface show unitree_hg/msg/LowState'
scripts/hackathon.sh status
scripts/hackathon.sh down [all]                     # build volumes are kept
```

Raw equivalents: `docker compose -f docker/compose.yaml up -d humble`,
`docker exec -it rbl-humble bash`, `docker compose -f docker/compose.yaml stop humble`.

Inside a container:
- ROS 2 defaults: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=1`,
  `CYCLONEDDS_URI=file:///etc/rbl/cyclonedds_lo.xml` (+ `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on Jazzy).
- **Run Unitree C++ SDK programs without the ROS library path**, e.g.
  `env -u LD_LIBRARY_PATH /opt/rbl/build/interop/rbl_lowstate_probe 1 50`. With ROS's
  `libddsc` 0.10.5 loaded, unitree_sdk2 (0.10.2) aborts (issue J2 / B4).
- Unitree example binaries in `/opt/rbl/build/unitree_sdk2/bin` were **compiled only**. Many send
  motor commands and/or use domain 0. Do not run them.
- To build your own ROS 2 packages, keep the sources in the repo and use
  `colcon --log-base /opt/rbl/colcon/log build --build-base /opt/rbl/colcon/build --install-base /opt/rbl/colcon/install --base-paths /ws/<path>`.

## Unitree Python SDK on macOS

`unitree_sdk2py`'s `RecurrentThread` uses Linux `timerfd`, so the low-level/arm-SDK examples crash on
macOS. In your own scripts call this first:
```python
from robotics.unitree_compat import sim_channel_init

sim_channel_init()  # macOS shims + DDS domain 1 on loopback; refuses domain 0 / real NICs
```
`scripts/hackathon.sh sim` runs the vendor G1 simulator and a separate client process this way.

LimX Oli and AgiBot A3 are **not installed**. Compatibility: [`docs/HACKATHON_SETUP.md`](docs/HACKATHON_SETUP.md) §3;
install recipes: [`docs/VENDOR_SETUP.md`](docs/VENDOR_SETUP.md).

## Dependency groups

| Group | Install | Contents |
|---|---|---|
| core | always | numpy, scipy, anyio, httpx, websockets, tenacity, pydantic(+settings), python-dotenv |
| `dev` (group) | default | pytest, pytest-asyncio, pytest-cov, ruff |
| `sim` | `--extra sim` | mujoco |
| `unitree` | `--extra unitree` | unitree-sdk2py (editable, from `sdk/`), cyclonedds==0.10.2 |
| `viz` | `--extra viz` | matplotlib (practice plots) |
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
