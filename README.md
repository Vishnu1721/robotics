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
| `scripts/` | `verify_env.py`, `fetch_sdks.sh`, `build_cyclonedds.sh`, `jazzy.sh` |
| `docker/` | `compose.yaml`, `jazzy/` (Dockerfile, DDS config, build script, self-test, interop probe) |

## Setup from scratch

```bash
cd ~/Downloads/robotics
df -h ~                                   # check free space first (~1.5 GB needed)
scripts/fetch_sdks.sh                     # vendor SDKs at pinned commits (~0.8 GB)
scripts/build_cyclonedds.sh               # CycloneDDS C 0.10.2 → .local/cyclonedds
export CYCLONEDDS_HOME="$PWD/.local/cyclonedds"
uv sync --extra sim --extra unitree       # core + dev + sim + Unitree SDK
cp .env.example .env                      # fill locally; never commit
uv run python scripts/verify_env.py --json logs/verify_report.json   # includes container checks
uv run pytest
```

`verify_env.py` flags: `--no-container` (macOS only), `--no-selftest` (skip the ~30 s ROS 2 test).

> `uv sync` removes extras you don't list. Always pass the same `--extra` flags
> (or `--all-extras`).

## ROS 2 Jazzy container (`rbl-jazzy`)

Ubuntu 24.04 + ROS 2 Jazzy (arm64) with Cyclone DDS, Unitree C++ SDK and `unitree_ros2` msgs.
Runs with **no network except loopback** (`network_mode: none`), so it can't reach any robot.
The repo is mounted **read-only** at `/ws`; build outputs persist in the Docker volume
`rbl_jazzy_opt` at `/opt/rbl`. Details: [`docs/COMPATIBILITY.md`](docs/COMPATIBILITY.md) §2.

```bash
# First time (≈1.6 GB image incl. base; refuses if < 6 GiB free)
scripts/jazzy.sh build            # docker compose -f docker/compose.yaml build
scripts/jazzy.sh up               # starts Docker Desktop if needed; container rbl-jazzy
scripts/jazzy.sh build-ws         # unitree_sdk2 + interop probe + unitree_ros2 → /opt/rbl
scripts/jazzy.sh selftest         # nodes, pub/sub, service, action, Cyclone DDS, Unitree interop

# Daily use
scripts/jazzy.sh up               # (container also auto-restarts with Docker Desktop)
scripts/jazzy.sh shell            # = docker exec -it rbl-jazzy bash  (ROS + Unitree env sourced)
scripts/jazzy.sh exec 'ros2 interface show unitree_hg/msg/LowState'
scripts/jazzy.sh status           # container / image / volume / free disk
scripts/jazzy.sh down             # stop; keeps /opt/rbl build volume
```

Raw equivalents: `docker compose -f docker/compose.yaml up -d`,
`docker exec -it rbl-jazzy bash`, `docker compose -f docker/compose.yaml stop`.

Inside the container:
- ROS 2 defaults: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=1`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `CYCLONEDDS_URI=file:///etc/rbl/cyclonedds_lo.xml`.
- **Run Unitree C++ SDK programs without the ROS library path**, e.g.
  `env -u LD_LIBRARY_PATH /opt/rbl/build/interop/rbl_lowstate_probe 1 50`. With ROS's
  `libddsc` 0.10.5 loaded, unitree_sdk2 (0.10.2) aborts (compatibility issue J2).
- Unitree example binaries in `/opt/rbl/build/unitree_sdk2/bin` were **compiled only**. Many send
  motor commands and/or use domain 0. Do not run them.
- To build your own ROS 2 packages, keep the sources in the repo and use
  `colcon --log-base /opt/rbl/colcon/log build --build-base /opt/rbl/colcon/build --install-base /opt/rbl/colcon/install --base-paths /ws/<path>`.

LimX Oli and AgiBot A3 are **not installed**. Requirements are in
[`docs/VENDOR_SETUP.md`](docs/VENDOR_SETUP.md).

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
