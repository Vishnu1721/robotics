# Practice 1: first hands-on module (simulation only)

Code: [`practice/practice1/`](../practice/practice1) · Tests: `tests/test_practice1_*.py` (75)
Reuses chapter 1 ([`docs/chapter1.md`](chapter1.md)): two-link arm, FK/IK, PID, `min_jerk`.

**Safety:** nothing here connects to a robot or sends a physical command. The G1 runs inside
an in-process MuJoCo model. The only DDS traffic comes from the optional vendor-simulator launcher,
which uses domain **1** on loopback **`lo0`** and never publishes `rt/lowcmd`. The action executor
refuses any adapter that doesn't declare `SIMULATION_ONLY = True`. A test checks that the practice
code imports no networking, ROS or vendor SDK modules (the launcher is the one documented exception).

---

## 0. Quick start: every demonstration

```bash
cd ~/Downloads/robotics
uv sync --extra sim --extra unitree --extra viz            # nothing new is downloaded

# 1. Existing Unitree G1 simulator: headless check (vendor bridge + DDS LowState on domain 1/lo0)
uv run python -m practice.practice1.launch_unitree_sim --headless --seconds 2
#    …with the vendor's own viewer window (macOS needs mjpython). G1 falls; that's expected:
uv run mjpython -m practice.practice1.launch_unitree_sim --gui            # add --band to hang it

# 2. Joint inspection (names, indices, positions, limits, velocities, torque)
uv run python -m practice.practice1.cli joints                 # all 29 G1 joints, rad
uv run python -m practice.practice1.cli joints --filter right_ --deg
uv run python -m practice.practice1.cli joints --json          # machine-readable
uv run python -m practice.practice1.cli --robot arm joints     # two-link arm

# 3. Two-link arm FK / IK / PID (chapter 1, already implemented)
uv run python -m practice.chapter1.demo                        # figures → practice/chapter1/output/

# 5–6. Greeting + action outcomes (G1 by default, or --robot arm)
uv run python -m practice.practice1.cli run greeting --plot practice/practice1/output/greet.png \
        --snapshots practice/practice1/output/greet_frames.png                     # SUCCEEDED
uv run python -m practice.practice1.cli run greeting --set cycles=2 arm=left amplitude=0.3
uv run python -m practice.practice1.cli run greeting --cancel-after 1.5                 # CANCELLED
uv run python -m practice.practice1.cli run greeting --timeout 1.0                      # TIMED_OUT
uv run python -m practice.practice1.cli run raise_hand --fault right_shoulder_roll_joint # TIMED_OUT
uv run python -m practice.practice1.cli run dance                                       # REJECTED
uv run python -m practice.practice1.cli run greeting --set period=0.3                   # REJECTED (too fast)
uv run python -m practice.practice1.cli run greeting --json                             # outcome as JSON

# 7. Interactive shell (realtime pacing; Ctrl+C during a gesture = cancel)
uv run python -m practice.practice1.cli                 # G1
uv run python -m practice.practice1.cli --robot arm     # two-link arm (+ fk/ik commands)
#   status · joints right_ · gestures · do greeting · do greeting cycles=2 timeout=3
#   do greeting cancel_after=1.5 · fault right_shoulder_roll_joint · do raise_hand · fault clear
#   plot · history · realtime off · reset · robot arm · fk 0.5 1.0 · ik 0.3 0.2 · quit

#    Live G1 viewer with the same gestures (opens a window):
uv run mjpython -m practice.practice1.viewer --set cycles=5
uv run mjpython -m practice.practice1.viewer --cancel-after 2.0

# 9. Tests
uv run pytest tests/test_practice1_*.py -v       # this module
uv run pytest                                    # everything
```
CLI exit codes: `0` = SUCCEEDED, `2` = any other final state.

---

## 1. Architecture

```
            CLI (cli.py)  ·  interactive Shell  ·  viewer.py (mjpython)
                                  │  submit(name, params, timeout) / run(on_feedback, cancel)
                                  ▼
                         ActionExecutor (actions.py)
          states · feedback · cancel · timeout · safe stop · history
                 │ builds                         │ validates
                 ▼                                ▼
       gestures.py (GESTURES)  ──keyframes──▶  trajectory.py (JointTrajectory, min-jerk,
                                              limits + margin, peak-speed check)
                                  │ set_joint_targets / step / read_state
                                  ▼
                      RobotAdapter (adapter.py, abstract, SIMULATION_ONLY)
                 ┌────────────────┴─────────────────┐
         G1SimAdapter                        TwoLinkArmSimAdapter
   g1_sim.G1MujocoSim (MuJoCo,               practice.chapter1 TwoLinkArm +
   vendor G1 XML, fixed base,                JointPositionController (PID plants)
   Unitree PD gains + gravity comp)
                 │
   joints.py (inspection, any MuJoCo model)

   launch_unitree_sim.py ── separate: runs the *vendor* simulator + DDS bridge (domain 1, lo0)
```

| File | Responsibility |
|---|---|
| `launch_unitree_sim.py` | Runs the existing `sdk/unitree_mujoco/simulate_python` for G1, unmodified (config injection, pygame stub, macOS thread shim) |
| `joints.py` | `inspect_joints(model, data)` → `JointInfo` (index, name, actuator, limits, pos, vel, torque, ctrl range) and `format_joint_table` |
| `g1_sim.py` | `G1MujocoSim`: fixed-base G1, Unitree PD law, optional gravity compensation, motor fault flags |
| `adapter.py` | `RobotAdapter` interface; `G1SimAdapter`, `TwoLinkArmSimAdapter`, `make_adapter` |
| `trajectory.py` | `Keyframe`, `validate_targets`, `JointTrajectory` (min-jerk), `TargetValidationError` |
| `gestures.py` | `greeting`, `raise_hand`, `home`, with parameter validation |
| `actions.py` | `ActionState`, `ActionFeedback`, `ActionHandle`, `ActionOutcome`, `ActionExecutor` |
| `cli.py` / `viewer.py` / `visualize.py` | User-facing demos, plots, offscreen snapshots |

### The RobotAdapter contract
```python
class RobotAdapter(ABC):
    SIMULATION_ONLY = True
    name: str; max_joint_speed: float                 # rad/s
    joint_names -> list[str]
    joint_limits() -> {name: (lower, upper)}          # rad
    control_dt -> float                               # s
    read_state() -> RobotState(time_s, positions, velocities, targets, faults)
    set_joint_targets({name: rad})                    # validated: known, finite, within limits
    step()                                            # advance one control period
    hold_current()                                    # safe stop helper
    reset(); inspect(); inject_fault(joint, "motor_off"); clear_faults()
```
The action layer only ever talks to this interface. The same `greeting` code drives a 29-DoF
humanoid and a 2-DoF planar arm, and a future backend (e.g. the vendor simulator over DDS) would
plug in here.

---

## 2. Concepts

**Joint space and units.** Everything is in rad, rad/s, s, N·m. "Index" = actuator/motor index;
for G1 it is the `LowCmd_`/`LowState_` motor order (verified by a test that parses Unitree's
`G1JointIndex` from `sdk/unitree_sdk2_python/example/g1/low_level/g1_low_level_example.py`).

**PD position control (as on Unitree motors).** The vendor bridge turns each `LowCmd_` motor command
into `tau = tau_ff + kp·(q_des − q) + kd·(dq_des − dq)`
(`sdk/unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py`, `LowCmdHandler`). `G1MujocoSim` does
exactly this with Unitree's example gains (Kp 60/100/40, Kd 1/2) at the 2 ms control period.

**Gravity compensation = feed-forward torque.** Plain PD sags under gravity by τ_gravity/kp
(chapter 1's d/kp offset): the G1 waist sags 0.46 rad and a raised shoulder 0.11 rad. Adding the
model's bias torque as `tau_ff` (the `tau` field of a motor command) reduces the error to < 0.03 rad.

**Validated targets.** Before anything moves, each keyframe is checked: known joints, finite values,
within limits minus a 0.02 rad margin, and min-jerk peak speed `1.875·|Δq|/T ≤ max_joint_speed`.
All problems are reported together; the robot does not move.

**Smooth interpolation.** Minimum-jerk `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵` between keyframes (zero
velocity and acceleration at each keyframe, so there are no jerks or velocity steps).

**Action lifecycle.**
```
submit ─invalid─▶ REJECTED (no motion)
   └▶ PENDING ─run─▶ RUNNING ─done & settled─▶ SUCCEEDED
                       ├─ cancel()/Ctrl+C ─▶ CANCELLED ┐
                       ├─ sim time > timeout ─▶ TIMED_OUT ├─▶ safe stop: hold measured position 0.3 s
                       └─ sim error ─▶ FAILED          ┘
```
* **Feedback** at 10 Hz: phase (`raise`, `wave 2/3 out`, `return`, `settling`), progress 0–1,
  elapsed sim time, current tracking error.
* **Cancellation** is a thread-safe flag checked every control tick. It can come from a feedback
  callback, another thread, Ctrl+C or `cancel_after_s` (a simulated operator).
* **Timeouts** use *simulated* time, so they're deterministic. Default = planned duration + 2 s.
  Two kinds: the deadline is hit mid-motion, or the motion finished but joints never settle within
  0.05 rad (e.g. a simulated `motor_off` fault).
* **Invalid actions:** unknown name, unknown/ill-typed/out-of-range parameters, unsafe targets,
  too-fast motion, non-positive timeout, or the executor is busy. All return REJECTED immediately
  with a message, and the simulation time and positions are unchanged (tested).
* **Safe stop:** hold the current measured position instead of snapping to a target.

---

## 3. Results (from this machine)

| Demo | Result |
|---|---|
| Vendor G1 simulator, headless 2 s | 29 actuators loaded; **643 `LowState` msgs** received on domain 1/`lo0`; G1 falls (pelvis 0.79 → 0.51 m) because no controller is attached |
| G1 greeting (defaults) | SUCCEEDED in 5.90 s sim (≈0.12 s wall); max tracking error 0.082 rad; final 0.004 rad; 59 feedback msgs |
| Two-link arm greeting | SUCCEEDED; max error 0.038 rad |
| Cancel at 1.5 s | CANCELLED; elapsed 1.8 s (incl. 0.3 s hold); joints at rest |
| `timeout=1.0` | TIMED_OUT "during motion" |
| `raise_hand` with right shoulder roll `motor_off` | TIMED_OUT "did not settle", error 1.42 rad (arm hangs under gravity) |
| `dance`, `amplitude=2`, `period=0.3`, `color=red` | REJECTED with specific messages |

G1 wave pose (right arm): shoulder roll −1.3 rad (arm out to the side), shoulder yaw −1.57 rad
(forearm up), elbow 0 ± 0.35 rad (the wave). Left arm: roll and yaw mirrored. I found the signs by
rendering candidate poses, and a test checks them with forward kinematics (hand above elbow,
elbow outside the shoulder, correct side).

---

## 4. Limitations (please read)

1. **No humanoid balance or locomotion.** On its floating base the G1 collapses within 2 s (tested),
   both in our sim and in the vendor simulator. Gestures therefore run on a **fixed-base model**: the
   pelvis is welded to the world 0.10 m above standing height (a virtual gantry), built in memory
   with `mujoco.MjSpec` from the unmodified vendor XML. Arm dynamics, gravity and torque limits are
   simulated. Balance, foot contacts, whole-body reaction to arm motion and walking are **not**.
   *Lesson learned:* my first version re-pinned the free joint after each step. That leaves the
   robot in free fall within every step, which hid gravity from the joints (an unpowered arm
   "floated"). A test now checks that an unpowered arm falls.
2. **Gravity compensation is idealised.** It uses the exact model (`qfrc_bias`). On hardware,
   Unitree's controller/firmware handles this; with plain PD you'd see the sag described above.
3. **The vendor simulator needs two macOS workarounds** (in memory only; vendor files are unchanged):
   `unitree_sdk2py.utils.thread.RecurrentThread` uses Linux `timerfd_create`, so it is shimmed with a
   `time.sleep` loop on macOS; and `pygame` (imported even with the joystick off) is stubbed. The GUI
   (`--gui`, `viewer.py`) needs `mjpython` and was **not exercised automatically** (it opens a window);
   only its imports are checked.
4. **Gestures use direct joint targets**, not Unitree's high-level `G1ArmActionClient`
   (`"face wave"`, `"high wave"`, …) or `LocoClient.WaveHand()`. Those are RPCs to the robot's own
   motion service and don't exist in this simulator.
5. **The two-link arm has no gravity** (planar, chapter-1 plant), so a `motor_off` joint simply
   stays where it is. Faults only cause a timeout if the joint has to move.
6. Simplified fault model (`motor_off` only); no sensor noise, latency, DDS packet loss or CRC.

---

## 5. Unitree SDK review: G1, R1, H2 (local clones only)

Sources are the official repos cloned in `sdk/` (pins in `sdk/versions.tsv`). Each fact below is
from a file in those clones (a read-only review; spot-checked by hand, and a test checks that every
path here exists). Nothing here was executed against hardware, and no API is assumed beyond what
the files contain.

### 5.1 Common to all three
* IDL: `unitree_hg` `LowCmd_` / `LowState_` (35 motor slots) on `rt/lowcmd` / `rt/lowstate`;
  `rt/secondary_imu`. Example: `sdk/unitree_sdk2/example/g1/low_level/g1_ankle_swing_example.cpp`.
* Low-level control period 2 ms (`control_dt_(0.002)`); arm-SDK examples use 20 ms.
* `mode_machine` is read from `LowState` and written back into `LowCmd`; `mode_pr` selects
  `PR = 0` (series pitch/roll) or `AB = 1` (parallel) ankle control.
* CRC: C++ `Crc32Core` (poly `0x04c11db7`); Python `unitree_sdk2py.utils.crc.CRC().Crc(msg)`
  (`sdk/unitree_sdk2_python/unitree_sdk2py/utils/crc.py`).
* Before low-level control, examples release the built-in controller with
  `b2::MotionSwitcherClient` (`CheckMode` / `ReleaseMode` loop):
  `sdk/unitree_sdk2/include/unitree/robot/b2/motion_switcher/motion_switcher_client.hpp`; Python
  `sdk/unitree_sdk2_python/unitree_sdk2py/comm/motion_switcher/motion_switcher_client.py`.
* **All examples hard-code DDS domain 0** (real robot), e.g. `ChannelFactory::Instance()->Init(0, …)`.
  The simulators default to domain 1 (`sdk/unitree_mujoco/simulate_python/config.py`,
  `sdk/unitree_mujoco/simulate/config.yaml`). Never run them unmodified on a network with a robot.

### 5.2 Model comparison

| | **G1** | **R1** | **H2** |
|---|---|---|---|
| Motors in examples | 29 (`G1_NUM_MOTOR`) | 26 full body (`R1_NUM_MOTOR`, compact→IDL map); upper-body A5: 12, A7: 16 | 31 (`H2_NUM_MOTOR`) |
| Head joints | none | IDL 29/30 | IDL 29 `HEAD_PITCH`, 30 `HEAD_YAW` |
| Ankle index 4 / 5 | Pitch(B) / Roll(A) | Pitch(B) / Roll(A) | **Roll / Pitch** |
| Waist 12 / 13 / 14 | Yaw / Roll / Pitch | **Roll / Yaw** / none | Yaw / Roll / Pitch |
| Arm-SDK topic | `rt/arm_sdk` | `rt/arm_sdk` | `rt/arm_sdk` |
| Arm-SDK weight | `motor_cmd[29].q` | **`mode_pr` = weight×100** | `motor_cmd[31].q` + `EnableArmSDK()` |
| Example gains (legs) | Kp 60/100/40, Kd 1/2 | Kp 200, Kd 3 | Kp 150–250, Kd 0.1–2 |
| `LocoClient::Start()` FSM | 500 | 811 | 601 |
| High-level clients | `g1::LocoClient`, `G1ArmActionClient`, `g1::AudioClient`, `g1::AgvClient` (G1D) | `r1::LocoClient`, `R1ArmActionClient` (defined *inside the example*), `r1::AudioClient` | `h2::LocoClient`, `h2::H2ArmActionClient`, `g1::AgvClient` (H2D) |
| MuJoCo model | `g1_29dof.xml` (29 act.), `g1_23dof.xml` | `R1_C++.xml` (29 act., **no head**) | `h2_mujoco.xml` (31 act.) |
| Python simulator (`config.py`) | **supported** | not listed | not listed |
| C++ simulator (`config.yaml`) | listed | not listed | listed |
| Example languages | C++, Python, ROS 2 | C++, Python | C++, Python, ROS 2 |

### 5.3 G1
* Joint enum `G1JointIndex` (0–28): `sdk/unitree_sdk2/example/g1/low_level/g1_ankle_swing_example.cpp`,
  `sdk/unitree_sdk2_python/example/g1/low_level/g1_low_level_example.py`. Indices 13/14 are marked
  "INVALID for g1 23dof/29dof with waist locked", and 20/21/27/28 "INVALID for g1 23dof".
* `LocoClient` service `"sport"` (`sdk/unitree_sdk2/include/unitree/robot/g1/loco/g1_loco_api.hpp`),
  methods used in `sdk/unitree_sdk2/example/g1/high_level/g1_loco_client_example.cpp`, including
  `Damp, Start, StandUp, ZeroTorque, StopMove, Move, SetVelocity, WaveHand, ShakeHand`.
  `WaveHand(bool turn_flag)` = `SetTaskId(turn_flag ? 1 : 0)`
  (`sdk/unitree_sdk2/include/unitree/robot/g1/loco/g1_loco_client.hpp`).
* `G1ArmActionClient` service `"arm"`; `ExecuteAction(id|name)`, `GetActionList`,
  `StopCustomAction`; action map incl. `"face wave"` 25, `"high wave"` 26, `"shake hand"` 27,
  `"release arm"` 99 (`sdk/unitree_sdk2/include/unitree/robot/g1/arm/g1_arm_action_client.hpp`).
  Actions are only allowed in FSM 500/501/801 (`…/g1/arm/g1_arm_action_error.hpp`).
* Arm SDK: `sdk/unitree_sdk2/example/g1/high_level/g1_arm7_sdk_dds_example.cpp` (17 joints incl.
  waist; weight in slot `kNotUsedJoint = 29`, ramped down on release); arm5 variant
  `g1_arm5_sdk_dds_example.cpp`; Python `sdk/unitree_sdk2_python/example/g1/high_level/g1_arm7_sdk_dds_example.py`.
* Other examples: `low_level/g1_dual_arm_example.cpp` (replays `behavior_lib/motion.seq`),
  `high_level/g1_userctrl_dds_example.cpp` (**commands all 29 joints incl. legs** via
  `rt/user_lowcmd`), `dex3/g1_dex3_example.cpp`, `audio/g1_audio_client_example.cpp`,
  read-only `low_level/terminations.cpp`. ROS 2: `sdk/unitree_ros2/example/src/src/g1/`.
* Model: `sdk/unitree_mujoco/unitree_robots/g1/g1_29dof.xml`; motor order doc
  `sdk/unitree_mujoco/unitree_robots/g1/g1_joint_index_dds.md`. The 23-DoF XML keeps 29 actuators
  (6 dummy joints) while the doc describes a compact 0–22 order. These two sources disagree.

### 5.4 R1
* Low level: `sdk/unitree_sdk2/example/r1/low_level/r1_ankle_swing_example.cpp` (26 motors; compact
  index → IDL slot map `joint_idx_in_idl`), upper-body `r1_A5_wrist_swing_example.cpp` /
  `r1_A7_wrist_swing_example.cpp`; Python `sdk/unitree_sdk2_python/example/r1/low_level/`.
* IDL joint enum `r1::JointIndex` (waist roll 12, waist yaw 13, "no pitch"; shoulders from 15;
  head 29/30): `sdk/unitree_sdk2/include/unitree/dds_wrapper/robots/r1/defines.h`.
* Arm SDK weight is `mode_pr` (`void weight(float coe) { msg_.mode_pr() = … }`) with 13 joints:
  `sdk/unitree_sdk2/include/unitree/dds_wrapper/robots/r1/r1_pub.h`.
* `r1::LocoClient` (`sdk/unitree_sdk2/include/unitree/robot/r1/loco/r1_loco_api.hpp`);
  `R1ArmActionClient` lives inside `sdk/unitree_sdk2/example/r1/high_level/r1_arm_action_example.cpp`,
  which warns that R1 has a different action-ID list than G1. No ID table was found locally beyond
  its usage text (27 shake hand, 99 release).
* No ROS 2 examples for R1 in the local clones. The MuJoCo R1 model (`r1/R1_C++.xml`) has no head actuators.

### 5.5 H2
* Low level: `sdk/unitree_sdk2/example/h2/low_level/h2_ankle_swing_example.cpp` (31 motors,
  `H2JointIndex`; ankle **roll before pitch**; PR mode only), `h2_dual_arm_example.cpp`; Python
  `sdk/unitree_sdk2_python/example/h2/low_level/h2_ankle_swing_example.py`. That Python file's enum
  disagrees with the C++ enum and the MuJoCo order for the waist and wrists. Only its ankle indices are used.
* Arm SDK: `sdk/unitree_sdk2/example/h2/high_level/h2_arm_sdk_dds_example.cpp`: weight slot
  `kArmSdkWeightJoint = 31`; requires FSM 4 or 703 and `loco_client.EnableArmSDK()` /
  `DisableArmSDK()`. 16 joints (2×7 arm + head).
* `h2::LocoClient` (`sdk/unitree_sdk2/include/unitree/robot/h2/loco/h2_loco_api.hpp`, adds
  `SET_ARM_SDK_STATUS`), `H2ArmActionClient`
  (`sdk/unitree_sdk2/include/unitree/robot/h2/arm/h2_arm_action_client.hpp`, local action list).
* Model: `sdk/unitree_mujoco/unitree_robots/h2/h2_mujoco.xml` (31 actuators incl. head).

### 5.6 Pitfalls when porting between models
1. Arm-SDK weight lives in three different places (G1 slot 29, H2 slot 31 + enable call, R1 `mode_pr`).
2. Ankle and waist index order differ (H2 ankle roll/pitch swapped; R1 waist roll/yaw swapped, no pitch).
3. R1 compact indices ≠ IDL indices; always go through the example's index map.
4. The vendor Python simulator selects `unitree_hg` only when `ROBOT == "g1"`, so R1/H2 aren't
   supported there as written; the C++ simulator auto-selects by actuator count.
5. G1 arm-action payloads differ between C++ (`action_id`) and Python/ROS 2 (`data`) clients.
6. CRC handling is inconsistent across arm-SDK examples (some C++ ones never set it).

**Relevance to this module:** our joint names/order follow G1's `G1JointIndex`, our PD law and gains
match the vendor bridge and G1 example, and a G1 gesture on hardware would go through `rt/arm_sdk`
(weight ramp, FSM preconditions) or `G1ArmActionClient`. Both are out of scope until hardware is approved.
