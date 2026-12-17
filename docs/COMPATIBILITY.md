# Compatibility plan: macOS arm64 host → Ubuntu / ROS 2 / vendor SDKs

_Last reviewed: 2026-12-14. Host: Apple Silicon (arm64), macOS 26.5, 16 GB RAM, ~6.5 GiB free disk._
_Vendor install requirements (LimX, AgiBot): [VENDOR_SETUP.md](VENDOR_SETUP.md)._

**Guiding rule:** macOS is the *editing and pure-Python simulation* host. Anything that ships Linux
binaries, needs ROS 2, or talks to a robot runs on **Ubuntu** (container now, native Linux / robot PC
later). Everything stays **simulation-only** until hardware use is explicitly approved.

## 1. What runs where

| Component | macOS arm64 native | Ubuntu 24.04 arm64 container | Ubuntu 22.04 arm64 container | Needs x86_64 Linux |
|---|---|---|---|---|
| MuJoCo (Python wheel) | ✅ verified | ✅ | ✅ | |
| Unitree MJCF models (G1/H1/H1-2/H2) | ✅ verified (load + step) | ✅ | ✅ | |
| `unitree_sdk2_python` + CycloneDDS 0.10.2 | ✅ verified (local C build) | ✅ | ✅ | |
| `unitree_mujoco/simulate_python` | ⚠️ likely (GLFW viewer; untested) | ✅ (needs X11/VNC for GUI) | ✅ | |
| `unitree_sdk2` (C++) | ❌ Linux ELF libs only | ✅ **verified**: lib + 64 examples built (not run) | ✅ | |
| `unitree_ros2` | ❌ | ✅ **verified on Jazzy** (unofficial; Unitree documents Foxy/Humble): 4 pkgs build | ✅ Humble (official) | |
| ROS 2 Jazzy | ❌ macOS is Tier 3 (source build only; don't) | ✅ **verified** (`rbl-jazzy`) | | |
| LimX Oli: `limxsdk` (lowlevel) | ❌ no macOS wheel | ✅ `manylinux_2_29_aarch64` wheel | ✅ | |
| LimX Oli: `humanoid-mujoco-sim` | ❌ | ⚠️ "limited": prebuilt `kinematic_projection` is x86_64-only | ⚠️ | ✅ (or amd64 emulation, slow) |
| LimX Oli: `humanoid-description` (URDF/MJCF) | ✅ (pure model files) | ✅ | ✅ | |
| AgiBot A3: `aimrt_mujoco_sim_a3` (native build) | ❌ | ⚠️ not the documented target | ✅ **Ubuntu 22.04 + ROS 2 Humble**, CMake 3.28, Rust, C++20 | |
| AgiBot A3: offline Python examples in that repo | ⚠️ maybe (Python 3.11 + uv; untested) | ✅ | ✅ | |
| AgiBot A3: `A3-A3U-robot-model` | ✅ (model files) | ✅ | ✅ | |

## 2. Container layout

1. **`rbl-jazzy`**: ✅ **built and verified** (`docker/compose.yaml`, `docker/jazzy/Dockerfile`).
   - Base `ros:jazzy-ros-base@sha256:c7f97b40…` (Ubuntu 24.04.5, arm64). Image `rbl/jazzy-dev:0.1`.
   - Adds `ros-jazzy-rmw-cyclonedds-cpp` (Cyclone **0.10.5**), `rosidl-generator-dds-idl`,
     `example-interfaces`, `demo-nodes-cpp`, and Unitree C++ deps (Eigen, yaml-cpp, fmt,
     Boost.ProgramOptions only).
   - `network_mode: none` (loopback only), repo mounted **read-only** at `/ws`, build outputs in the
     named volume `rbl_jazzy_opt` → `/opt/rbl`. `restart: unless-stopped`.
   - Env: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=1`,
     `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `CYCLONEDDS_URI=/etc/rbl/cyclonedds_lo.xml`.
2. **`rbl-humble`**: ✅ **built and verified 2026-12-17** (Ubuntu 22.04.5 + Humble). See [HACKATHON_SETUP.md](HACKATHON_SETUP.md).
3. **x86_64 Linux machine** (only if LimX's full `humanoid-mujoco-sim` or AgiBot SONIC is required).

Don't add a GUI desktop image (`osrf/ros:jazzy-desktop` is 3 GB+) unless RViz is really needed;
prefer headless + MuJoCo viewer on macOS.

### Verified in `rbl-jazzy` (`scripts/rosdev.sh jazzy selftest`; Humble: see HACKATHON_SETUP.md)
Nodes/discovery, C++→Python and Python→C++ pub/sub, service (C++ server), action (separate-process
server with feedback), unitree_go/hg/api message typesupport, and **unitree_sdk2 C++ (Cyclone 0.10.2)
→ ROS 2 Jazzy (Cyclone 0.10.5) interop** on `/lowstate` (synthetic state, never LowCmd).

### Jazzy compatibility issues found
| # | Issue | Impact | Mitigation |
|---|---|---|---|
| J1 | Unitree officially supports only Foxy/Humble for `unitree_ros2` | No vendor support on Jazzy | Verified: msgs + example pkg build cleanly; wire interop works |
| J2 | **CycloneDDS library clash.** With ROS sourced, `LD_LIBRARY_PATH` overrides unitree_sdk2's RUNPATH → loads ROS `libddsc` 0.10.5 + Unitree `libddscxx` 0.10.2 | **Unitree binaries abort** (`SIGABRT`, iceoryx assertion in `dds_write`) | Run unitree_sdk2 programs **without** ROS env (`env -u LD_LIBRARY_PATH …`); build them in a non-ROS shell (done by `build_workspace.sh`) |
| J3 | `unitree_ros2/setup.sh`, `cyclonedds.xml` hard-code `foxy` and NICs `enp3s0`/`enp2s0` | Would bind to a real robot NIC | Not used. Container uses `/etc/rbl/rbl_env.sh` + loopback config |
| J4 | README step "compile cyclonedds 0.10.x for ROS" | Not needed on Jazzy (ships 0.10.5) | Skipped, same as Unitree's Humble guidance |
| J5 | `unitree_sdk2` README asks for `libboost-all-dev` | ~500 MB extra | Only `Boost.ProgramOptions` is used; installed just that |
| J6 | Linux `lo` has no MULTICAST flag | Default Cyclone multicast discovery fails on loopback | Container config uses unicast peers `127.0.0.1` + auto participant index |
| J7 | Upstream warning `ut_errror.hpp: backslash-newline at end of file` | Cosmetic | None needed |
| J8 | `unitree_sdk2/example/helloworld` hard-codes DDS domain **0** (real-robot domain) | Safety | Not run; own probe refuses domain 0 |

## 3. Cyclone DDS strategy

- Unitree robots run **CycloneDDS 0.10.2**. ROS 2 Jazzy's `rmw_cyclonedds_cpp` uses the **0.10.x**
  line (0.10.5): **wire compatibility verified** in `rbl-jazzy` (unitree_sdk2 → ROS 2 `/lowstate`).
  Keep the two *libraries* in separate processes and separate `LD_LIBRARY_PATH`s (issue J2).
- macOS host: CycloneDDS C 0.10.2 is built into `.local/cyclonedds` (no sudo) and the Python binding
  `cyclonedds==0.10.2` is compiled against it (no cp311 macOS arm64 wheel exists).
- **Domains:** Unitree sim uses `DOMAIN_ID=1`; real robots use `0`. This project uses **1 only**.
- **Network isolation:** `simulation/cyclonedds_lo0.xml` pins DDS to loopback `lo0`.
  Export `CYCLONEDDS_URI=file://$PWD/simulation/cyclonedds_lo0.xml` for every sim session.
- **Docker Desktop caveat:** DDS multicast discovery between the macOS host and containers is
  unreliable (containers run in a Linux VM). Keep all DDS participants for a test *in the same
  place* (all on macOS, or all in one container), or configure unicast `<Peers>` explicitly.

## 4. Robot-specific notes

### Unitree (G1 / H1 / H1-2 / H2)
- Develop against `unitree_mujoco` + `unitree_sdk2_python` on macOS (domain 1, `lo0`).
- `unitree_mujoco/simulate_python/config.py` defaults to `INTERFACE = "lo"` (Linux name);
  on macOS this must be `lo0`. Change a local copy, not the vendor clone.

### LimX Oli (HU_D04)
- Official repos: `limxdynamics/limxsdk-lowlevel`, `humanoid-description`, `humanoid-mujoco-sim`,
  `humanoid-rl-deploy-cpp`, `humanoid-rl-isaaclab`.
- SDK is "dependency-free" C++11/Python, but prebuilt only for Linux x86_64/aarch64/arm32 and
  Windows. LimX recommends Ubuntu 20.04 + ROS Noetic for algorithm work; ROS 2 builds are supported via
  ament. Its sim talks to the SDK over `127.0.0.1` (not DDS).
- Isaac Lab training (`humanoid-rl-isaaclab`) needs an NVIDIA GPU, so it isn't possible on this Mac.

### AgiBot A3 / A3 Ultra
- Official repos: `AgibotTech/aimrt_mujoco_sim_a3`, `A3-A3U-robot-model`, `sonic_for_a3`.
- Simulator uses **AimRT + iceoryx** (shared memory, not DDS) and a 31-axis `hal_ethercat` interface;
  documented on **Ubuntu 22.04 + ROS 2 Humble**. This conflicts with Jazzy → separate container.
- Its "MuJoCo Studio" path requires Python 3.12; this project is 3.11. Use a separate venv if needed.

## 5. Open items before hardware (explicitly out of scope now)
- Confirm which robots RB Labs will provide and their firmware/SDK versions.
- Confirm whether RB Labs supplies a Linux PC/robot PC; plan to deploy from Linux, not macOS.
- Write a hardware safety checklist (e-stop, gantry, damping mode) before any motor command.
