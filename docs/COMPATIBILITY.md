# Compatibility plan: macOS arm64 host → Ubuntu / ROS 2 / vendor SDKs

_Last reviewed: 2026-12-14. Host: Apple Silicon (arm64), macOS 26.5, 16 GB RAM, ~12 GiB free disk._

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
| `unitree_sdk2` (C++) | ❌ Linux ELF libs only | ✅ aarch64 libs shipped | ✅ | |
| `unitree_ros2` | ❌ | ✅ **Jazzy** (unofficial; Unitree documents Foxy/Humble) | ✅ Humble (official) | |
| ROS 2 Jazzy | ❌ macOS is Tier 3 (source build only; don't) | ✅ Tier 1 | | |
| LimX Oli: `limxsdk` (lowlevel) | ❌ no macOS wheel | ✅ `manylinux_2_29_aarch64` wheel | ✅ | |
| LimX Oli: `humanoid-mujoco-sim` | ❌ | ⚠️ "limited": prebuilt `kinematic_projection` is x86_64-only | ⚠️ | ✅ (or amd64 emulation, slow) |
| LimX Oli: `humanoid-description` (URDF/MJCF) | ✅ (pure model files) | ✅ | ✅ | |
| AgiBot A3: `aimrt_mujoco_sim_a3` (native build) | ❌ | ⚠️ not the documented target | ✅ **Ubuntu 22.04 + ROS 2 Humble**, CMake 3.28, Rust, C++20 | |
| AgiBot A3: offline Python examples in that repo | ⚠️ maybe (Python 3.11 + uv; untested) | ✅ | ✅ | |
| AgiBot A3: `A3-A3U-robot-model` | ✅ (model files) | ✅ | ✅ | |

## 2. Target container layout (not created yet: needs Docker daemon + ~2–4 GB disk)

1. **`rbl-jazzy`**: `ros:jazzy-ros-base` (Ubuntu 24.04 Noble, arm64, ~0.8–1 GB).
   - `ros-jazzy-rmw-cyclonedds-cpp`; set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
   - Build `unitree_ros2/cyclonedds_ws` (`unitree_go`, `unitree_hg`, `unitree_api` msgs) with colcon.
   - Unitree C++ SDK (`unitree_sdk2`) builds here against its bundled aarch64 libs.
   - LimX `limxsdk` aarch64 wheel installs here.
2. **`rbl-humble`** (only if AgiBot A3 is in scope): `ros:humble-ros-base` (Ubuntu 22.04) for AgiBot's
   AimRT-based simulator, which documents Humble, not Jazzy.
3. **x86_64 Linux machine** (only if LimX's `humanoid-mujoco-sim` is required with full features).
   Running `linux/amd64` images under emulation on Apple Silicon works but is slow; avoid for physics.

Mount this repo into containers read-write (`-v ~/Downloads/robotics:/ws`) so sources are shared and
no second copy uses disk. Don't add a GUI desktop image (`osrf/ros:jazzy-desktop` is 3 GB+) unless
RViz is really needed; prefer headless + MuJoCo viewer on macOS.

## 3. Cyclone DDS strategy

- Unitree robots run **CycloneDDS 0.10.2**. ROS 2 Jazzy's `rmw_cyclonedds_cpp` uses the **0.10.x**
  line, which is wire-compatible. Unitree's README says "if using Humble, the CycloneDDS compile step
  can be skipped"; the same reasoning applies to Jazzy (0.10.x). **Verify in the container** with
  `ros2 topic list` against the Unitree MuJoCo sim before relying on it.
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
