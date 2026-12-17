# Hackathon setup: RB Labs humanoid hackathon

_Prepared 2026-12-17 on Apple M4, macOS 26.5, 16 GB RAM, Docker Desktop 4.56.0. Everything here was
run in simulation or isolated loopback; **nothing has connected to a physical robot.**_

Related docs: [COMPATIBILITY.md](COMPATIBILITY.md) (Jazzy issues J1–J8) ·
[VENDOR_SETUP.md](VENDOR_SETUP.md) (LimX/AgiBot install recipes) ·
[practice1.md](practice1.md) (G1 sim, RobotAdapter, Unitree SDK review).

---

## 1. Day-of commands

```bash
cd ~/Downloads/robotics
scripts/hackathon.sh check            # disk, memory, tools, Docker (seconds, read-only)
scripts/hackathon.sh up               # Docker Desktop + rbl-humble   (`up all` = humble + jazzy)
scripts/hackathon.sh verify --quick   # full report without the ~30 s ROS self-tests
scripts/hackathon.sh verify           # full report incl. ROS 2 self-tests in both containers
scripts/hackathon.sh selftest         # ROS 2 topics/services/actions/pub-sub + Unitree DDS interop
scripts/hackathon.sh sim              # macOS: vendor G1 simulator + cross-process DDS client
scripts/hackathon.sh test             # pytest (186 tests, ~40 s incl. DDS cross-process checks)
scripts/hackathon.sh shell            # bash in rbl-humble (ROS + Unitree env sourced)
scripts/hackathon.sh down             # stop containers (build volumes kept)
```

Lower-level helpers: `scripts/rosdev.sh <humble|jazzy> build|up|shell|exec|build-ws|selftest|status|down`
(`scripts/jazzy.sh` = `rosdev.sh jazzy`). Rebuild from scratch: `scripts/hackathon.sh build humble`.

If `uv sync` ever runs, keep the extras, otherwise the Unitree SDK is removed:
```bash
CYCLONEDDS_HOME=$PWD/.local/cyclonedds uv sync --extra sim --extra unitree --extra viz
```

---

## 2. What is installed and verified

| Layer | What | Verified |
|---|---|---|
| macOS native | Python 3.11 venv, MuJoCo 4.1.0, `unitree_sdk2py` + CycloneDDS 0.10.2 (local build), matplotlib | `verify_env.py`: DDS loopback pub/sub, G1/H1/H1-2 models load + step |
| macOS native | **Vendor G1 simulator** (`sdk/unitree_mujoco/simulate_python`, unmodified) | headless: ~400–650 `LowState` msgs/2 s on domain 1 / `lo0` |
| macOS native | **Your code ⇄ vendor sim, separate processes** (`scripts/sim_bridge_check.py`) | 1 402–1 478 msgs received in 4 s |
| `rbl-humble` | Ubuntu 22.04.5, ROS 2 Humble, `rmw_cyclonedds_cpp` (Cyclone 0.10.5), digest-pinned arm64 base | self-test **17/17 PASS** |
| `rbl-humble` | `unitree_sdk2` C++ (lib + 64 examples, compiled not run), `unitree_ros2` msgs (`unitree_go/hg/api`) + example pkg | built in ~3.5 min |
| `rbl-jazzy` | Ubuntu 24.04.5, ROS 2 Jazzy, same packages | self-test **17/17 PASS** |

Self-test checks (both containers, `docker/common/ros2_selftest.py`): loopback-only network,
domain ≠ 0, RMW = Cyclone, node discovery, `ros2 topic/node/service/action list`, C++→Python and
Python→C++ pub/sub, service call (2 + 3 = 5), action with feedback (Fibonacci), Unitree message
type support, and **unitree_sdk2 C++ (Cyclone 0.10.2) → ROS 2 `/lowstate`** (synthetic state, never
`LowCmd`).

Disk: images `rbl/humble-dev` 1.33 GB, `rbl/jazzy-dev` 1.57 GB; ~12.7 GiB free after setup.

---

## 3. Platform compatibility per robot

Legend: ✅ verified here · 🟡 expected to work, not run · ❌ not supported · 🔒 needs the real robot

| Robot / SDK piece | macOS native | `rbl-humble` (arm64) | `rbl-jazzy` (arm64) | Notes / missing deps |
|---|---|---|---|---|
| **G1** MuJoCo model + our practice sim | ✅ | 🟡 | 🟡 | 29 DoF; no balance controller → fixed-base gantry |
| **G1** vendor Python simulator | ✅ (with shims) | 🟡 (needs `pip mujoco unitree_sdk2py`, not installed) | 🟡 | macOS needs `robotics.unitree_compat` (timerfd) + pygame stub |
| G1/R1/H2 **C++ SDK** (`unitree_sdk2`) | ❌ Linux ELF libs | ✅ built | ✅ built | Humble: needed yaml-cpp alias shim (see §5) |
| G1/R1/H2 **ROS 2 msgs** (`unitree_ros2`) | ❌ | ✅ (Humble = Unitree's recommended distro) | ✅ (unofficial) | R1 has no ROS 2 examples in the clone |
| G1/R1/H2 **Python low-level / arm-SDK examples** | ⚠️ only via `robotics.unitree_compat` | 🟡 (Python 3.10; `unitree_sdk2py` not installed in image) | 🟡 | 8 of 15 examples use `RecurrentThread` (Linux `timerfd`); all hard-code domain 0 |
| G1/R1/H2 **high-level clients** (`LocoClient`, `ArmActionClient`, `AudioClient`) | 🔒 | 🔒 | 🔒 | RPC to the robot's own services; no simulator provides them |
| **R1** simulation | ❌ | ❌ | ❌ | `R1_C++.xml` exists (29 act., no head), but neither vendor simulator lists R1 |
| **H2** simulation | model loads ✅ | 🟡 (vendor C++ sim lists `h2`; GUI, not built) | 🟡 | Python vendor sim selects `unitree_hg` only for `g1` |
| **LimX Oli** `limxsdk` 4.1.2 | ❌ (Linux/Windows wheels only) | ✅ **aarch64 wheel imports** on Ubuntu 22.04 / Py 3.10, no missing libs (throwaway, no-network container; not installed) | 🟡 | `RobotType.Humanoid`; `init("127.0.0.1")` = sim, `init("10.192.1.2")` = robot |
| LimX `humanoid-mujoco-sim` | ❌ | ⚠️ "limited" on aarch64 (`kinematic_projection` x86_64-only) | ⚠️ | Full sim needs **x86_64 Linux** |
| LimX `humanoid-rl-deploy-ros2` | ❌ | 🟡 (Humble target; needs ONNX Runtime arm64) | ❌ distro | Not installed |
| **AgiBot A3** `aimrt_mujoco_sim_a3` offline Python examples | 🟡 (Py 3.11 + uv; separate venv) | 🟡 | — | pins `mujoco-core==4.0.1` (≠ our 4.1.0) → separate venv |
| AgiBot A3 native simulator (AimRT + iceoryx) | ❌ | 🟡 documented target (Humble) | ❌ | Needs Rust + CMake ≥ 3.28 (Ubuntu 22.04 has 3.22) + X11 libs |
| AgiBot A3 SONIC controller | ❌ | ❌ | ❌ | x86 deployment package |
| AgiBot `agibot_agentsdk_sample_code` | n/a | n/a | n/a | LLM/ASR app sample (hospital guide), not motion control; needs vendor platform credentials |

Unitree example inventory with file paths: [practice1.md §5](practice1.md). LimX/AgiBot install recipes:
[VENDOR_SETUP.md](VENDOR_SETUP.md).

---

## 4. Networking: Mac vs Docker vs physical robot

```
 ┌──────────────── macOS host ────────────────┐      ┌──────── Docker Desktop VM (LinuxKit) ────────┐
 │ lo0 (loopback)   en0 (Wi-Fi)  en1–en4 (USB/ │      │  rbl-humble / rbl-jazzy                      │
 │ Thunderbolt Ethernet adapters)              │      │  network_mode: none → only `lo` inside        │
 │                                             │      │  DDS: domain 1, unicast peers 127.0.0.1       │
 │ vendor G1 sim ⇄ your Python client          │  ✗   │  ROS 2 nodes ⇄ ROS 2 nodes ⇄ unitree_sdk2 C++ │
 │ DDS domain 1 on lo0  (verified)             │◀────▶│  (verified)                                   │
 └─────────────────────────────────────────────┘ no   └───────────────────────────────────────────────┘
                                                 DDS path between the two (by design)
```

| | macOS host | Docker container (ours) | Physical robot network |
|---|---|---|---|
| Interface names | `lo0`, `en0`, `en1`… (no `enp3s0`) | `lo` only (`network_mode: none`) | Linux: `enp3s0`/`enp2s0`/`eth0`… (Unitree docs) |
| DDS domain | 1 (sim) | 1 (sim) | **0** (all Unitree examples hard-code it) |
| Discovery | Cyclone multicast on `lo0` works | Linux `lo` has no MULTICAST flag → our config uses unicast peers | Multicast on the robot Ethernet |
| Unitree addressing | — | — | Computer set to **192.168.123.99/24** (manual IPv4) per `sdk/unitree_ros2/README.md` |
| LimX addressing | — | — | SDK `init("10.192.1.2")` (LimX README) |
| AgiBot A3 sim transport | — | iceoryx shared memory (same IPC namespace) | AimRT/iceoryx on the robot computer |

**Why containers can't talk to the robot (and that's intended):** Docker Desktop on macOS runs
containers inside a Linux VM behind NAT. DDS discovery relies on UDP multicast, which doesn't cross
that NAT. Our containers go further and have *no* network at all. Even if Docker Desktop's opt-in
host networking were enabled, DDS multicast to a USB-Ethernet adapter on the Mac is **untested**, so
don't plan on it.

**Why the Mac itself is a poor robot-control host:** the Unitree C++ SDK and ROS 2 are Linux-only;
`unitree_sdk2py` needs our shims on macOS; macOS NIC names differ from the docs; and Wi-Fi plus a USB
Ethernet adapter on the same machine makes it easy to bind DDS to the wrong interface.

### Recommended topology for the event (requires explicit approval before any use)
1. **Develop and test on the Mac** in simulation (this repo, domain 1, loopback).
2. **Deploy from a native Linux machine** wired to the robot: the organiser's robot PC/dev PC, or
   an Ubuntu 22.04 + ROS 2 Humble laptop. Copy the code; build there (the same `docker/common` scripts
   and `unitree_ros2` work natively on Humble).
3. On that Linux machine only, and only once approved: set the static IP from the robot vendor's
   docs, select the robot NIC explicitly, switch to domain 0, and follow the vendor's safety
   procedure (gantry/hoist, damping mode, e-stop, `MotionSwitcherClient.ReleaseMode` only when told to).

### Safety rules that stay in force
- `ROBOT_MODE=sim`, DDS domain 1, loopback interfaces. `robotics.unitree_compat.sim_channel_init()`
  refuses domain 0 and non-loopback interfaces.
- Never run vendor examples unmodified: they use domain 0 and many send motor commands
  (`rt/lowcmd`, `rt/arm_sdk`, `rt/user_lowcmd`; `g1_userctrl_dds_example` commands the legs).
- Don't put the Mac on the robot's network.

---

## 5. Blockers found and the workarounds in place

| # | Blocker | Workaround | Alternative |
|---|---|---|---|
| B1 | `unitree_sdk2py.utils.thread` uses Linux `timerfd` → low-level Python crashes on macOS | `src/robotics/unitree_compat.py` (`install_macos_shims`, `sim_channel_init`) | Run Python on Linux (robot PC) |
| B2 | Vendor sim bridge imports `pygame` even with joystick off | stub in `practice/practice1/launch_unitree_sim.py` | `uv add pygame` (≈13 MB) if a gamepad is needed |
| B3 | `unitree_sdk2` example `h2x` links `yaml-cpp::yaml-cpp`; Ubuntu 22.04 has yaml-cpp 0.7.0 (target `yaml-cpp`) → CMake generate fails on Humble | `docker/common/yaml_cpp_compat.cmake` via `-DCMAKE_PROJECT_INCLUDE` (vendor tree untouched) | `-DBUILD_EXAMPLES=OFF` (library only) |
| B4 | With ROS sourced, unitree_sdk2 binaries load ROS's `libddsc` (0.10.5) + Unitree's `libddscxx` (0.10.2) → abort | run them with `env -u LD_LIBRARY_PATH …` (self-test enforces + demonstrates) | — |
| B5 | No humanoid balance controller in any local simulator | fixed-base G1 (gantry) for upper-body work | vendor RL policies (not downloaded; often need GPU/x86) |
| B6 | LimX full sim x86_64-only; AgiBot SONIC x86 | — | x86_64 Linux machine, or vendor-provided hardware at the event |
| B7 | AgiBot native sim needs CMake ≥ 3.28 + Rust on Ubuntu 22.04 | not installed | Kitware apt / `pip install cmake`, `rustup`, in a dedicated container (~2 GB) |
| B8 | `ros2 action list` has no `--no-daemon` flag (unlike topic/service/node) | self-test handles it | — |

---

## 6. Troubleshooting

| Symptom | Fix |
|---|---|
| `Cannot connect to the Docker daemon` | `scripts/hackathon.sh up` (starts Docker Desktop) |
| `rbl-humble is not running` | `scripts/rosdev.sh humble up` |
| ROS packages missing in container shell | `source /etc/rbl/rbl_env.sh` (auto in `scripts/hackathon.sh shell`) |
| `unitree_hg` not found in container | `scripts/rosdev.sh humble build-ws ros2` |
| Unitree C++ program aborts with an iceoryx assertion | run it with `env -u LD_LIBRARY_PATH` (B4) |
| `AttributeError … timerfd_create` on macOS | call `robotics.unitree_compat.sim_channel_init()` before using unitree_sdk2py |
| `import unitree_sdk2py` fails after `uv sync` | re-sync with `CYCLONEDDS_HOME` + `--extra unitree` (see §1) |
| Disk < 6 GiB | `scripts/*` refuse to build; free space (don't prune other projects' Docker images without checking) |
