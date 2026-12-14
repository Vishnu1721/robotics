# LimX Oli & AgiBot A3: install requirements (NOT installed yet)

_Prepared 2026-12-14 from the vendors' official GitHub READMEs (read-only; nothing downloaded)._
Neither environment is installed. Free disk is ~6.5 GiB (stop line: 6 GiB), so **free space
first**. Each environment below needs a new Ubuntu 22.04 image (~1–3 GB) plus sources.

Simulation-only rules still apply: domain/IPC isolation, `network_mode: none`, and no real-robot
IPs. Both vendors' SDKs switch to hardware purely by IP/transport, so this is critical (see below).

---

## LimX Oli (HU_D04)

### Official repos
| Repo | Size | Role |
|---|---|---|
| `limxdynamics/limxsdk-lowlevel` | ~520 MB (prebuilt libs + wheels for all platforms) | Low-level SDK (C++11 + Python), `Humanoid` robot type |
| `limxdynamics/humanoid-description` | ~245 MB | URDF / MJCF / USD for HU_D04 (+ legacy HU_D03) |
| `limxdynamics/humanoid-mujoco-sim` | ~35 MB (+ submodules above) | MuJoCo simulator speaking the limxsdk protocol on 127.0.0.1 |
| `limxdynamics/humanoid-rl-deploy-ros2` | ~17 MB | ONNX RL deployment, **ROS 2 Humble / Ubuntu 22.04** |
| `limxdynamics/humanoid-rl-isaaclab` | ~16 MB | Isaac Lab training. **Needs NVIDIA GPU, impossible on this Mac** |

### Platform support
| Item | macOS arm64 | Linux aarch64 (Docker on this Mac) | Linux x86_64 |
|---|---|---|---|
| `limxsdk` Python wheel (`cp38-abi3`) | ❌ none | ✅ `manylinux_2_29_aarch64` | ✅ |
| `limxsdk` C++ lib | ❌ | ✅ `lib/aarch64` | ✅ |
| `humanoid-mujoco-sim` | ❌ | ⚠️ "limited": `prebuild/kinematic_projection` is x86_64-only | ✅ documented target |
| `humanoid-rl-deploy-ros2` | ❌ | ⚠️ untested (Humble arm64 exists; ONNX Runtime arm64 needed) | ✅ Ubuntu 22.04 + Humble |
| MJCF/URDF models only | ✅ load in our macOS MuJoCo | ✅ | ✅ |

### Install recipe (for later, in a separate `rbl-humble` container)
```bash
# Inside Ubuntu 22.04 + ROS 2 Humble container (network enabled only for the install step)
git clone --recurse-submodules --depth 1 https://github.com/limxdynamics/humanoid-mujoco-sim.git
cd humanoid-mujoco-sim
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt                           # mujoco>=3.0.0
pip install limxsdk-lowlevel/python3/aarch64/limxsdk-*.whl # amd64/ on x86_64 hosts
export ROBOT_TYPE=HU_D04_01                               # or HU_D03_03
python simulator.py                                       # GUI, so needs X11/VNC from a container
```
Upstream C++ deps (from the limxsdk README, ROS path): `cmake build-essential libpcl-dev
libeigen3-dev libopencv-dev libmatio-dev python3-pip libboost-all-dev libtbb-dev liburdfdom-dev
liborocos-kdl-dev`. That list is large (PCL + all of Boost); install only what a chosen package needs.

### Safety notes
- `robot.init("127.0.0.1")` = simulator; `robot.init("10.192.1.2")` = **real robot**. Never use
  10.192.1.x. Running in a `network_mode: none` container makes this unreachable by construction.
- Transport is LimX's own protocol, not DDS, so `ROS_DOMAIN_ID` gives no protection here.

### Compatibility issues
- Not ROS 2 Jazzy: LimX documents ROS Noetic (Ubuntu 20.04) and ROS 2 Humble (Ubuntu 22.04).
- Full-featured sim is x86_64-only. On Apple Silicon use an x86_64 Linux machine, or accept
  `linux/amd64` emulation in Docker (slow; not suitable for 1 kHz physics).
- Disk: `--recurse-submodules` pulls limxsdk-lowlevel (~520 MB, wheels for every platform) and
  humanoid-description (~245 MB). Use `--depth 1` and consider sparse checkout.

---

## AgiBot A3 / A3 Ultra

### Official repos
| Repo | Size | Role |
|---|---|---|
| `AgibotTech/aimrt_mujoco_sim_a3` | ~14 MB | MuJoCo 4.0.1 + AimRT simulator, hardware-compatible `hal_ethercat` interface (31 axes) |
| `AgibotTech/A3-A3U-robot-model` | ~38 MB | Models: `a3_{p1d0,t2d0,t2d5,t3d0}`, `a3_ultra_*` |
| `AgibotTech/sonic_for_a3` | ~109 MB | SONIC whole-body controller adaptation; deployment package is **x86** |

### Requirements (native build, from README)
- **Ubuntu 22.04 + ROS 2 Humble**, CMake ≥ 3.28, **Rust** toolchain, C++20 compiler.
- apt: `build-essential libacl1-dev libssl-dev libgl1-mesa-dev libx11-dev libxinerama-dev libxcursor-dev libxrandr-dev`
- Transport: **AimRT + iceoryx** (shared memory). Controller and simulator must share an IPC
  namespace. This is not DDS, so it won't interoperate with our Jazzy/Cyclone setup directly.
- Python: offline headless examples use **Python 3.11** + uv; `requirements-sim.txt` pins
  **`mujoco-core==4.0.1`**, `numpy>=1.26,<3`, `PyYAML>=6,<7`. "MuJoCo Studio" requires **Python 3.12**.

### Install recipe (for later)
```bash
# (a) Headless Python examples: may run on macOS; untested. Use a SEPARATE venv, because
#     mujoco-core==4.0.1 conflicts with this project's mujoco 4.1.0.
git clone --depth 1 https://github.com/AgibotTech/aimrt_mujoco_sim_a3.git ~/Downloads/agibot_a3_sim
cd ~/Downloads/agibot_a3_sim && ./tools/install_sim.sh --headless
.venv/bin/python examples/locomotion/run.py a3_ultra pd --record /tmp/a3u.npz

# (b) Full simulator: Ubuntu 22.04 + Humble container
source /opt/ros/humble/setup.bash
sudo apt install build-essential libacl1-dev libssl-dev libgl1-mesa-dev libx11-dev \
     libxinerama-dev libxcursor-dev libxrandr-dev
./build.sh && ./build/install/bin/start_t3d0.sh flat headless
```

### Compatibility issues
- Humble, not Jazzy → needs its own Ubuntu 22.04 container (ROS 2 distros shouldn't be mixed).
- Ubuntu 22.04 ships CMake 3.22; README requires 3.28 → needs Kitware apt repo or pip `cmake`.
- `mujoco-core==4.0.1` pin conflicts with our `mujoco 4.1.0` → never install into this `.venv`.
- SONIC deployment package is x86 → closed-loop SONIC tests need x86_64 Linux (plus
  "unprivileged Linux namespaces" and iproute2 per README).

---

## Proposed `rbl-humble` container (shared by LimX + AgiBot, when approved)
- Base: `ros:humble-ros-base` (Ubuntu 22.04, arm64), pinned by digest; estimated +0.8–1.5 GB.
- Same pattern as `rbl-jazzy`: `network_mode: none` at runtime, repo mounted read-only, builds
  in a named volume, `ROBOT_MODE=sim`.
- Disk needed before starting: ≥ 6 GiB free **after** the image + ~1 GB sources/builds.
- x86_64-only parts (LimX full sim, AgiBot SONIC): plan an x86_64 Linux machine instead.
