"""In-process Unitree G1 MuJoCo simulation on a virtual gantry (no DDS, no network).

Model: the existing sdk/unitree_mujoco/unitree_robots/g1/scene.xml (29 DoF, torque motors). The
vendor XML is not modified. A fixed-base variant is compiled in memory with mujoco.MjSpec.

Control law per motor, the same one the vendor bridge applies to a LowCmd_
(sdk/unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py, LowCmdHandler):

    tau = tau_ff + kp·(q_des − q) + kd·(dq_des − dq),   clipped to the actuator ctrlrange (N·m)

kp/kd come from Unitree's G1 low-level example
(sdk/unitree_sdk2_python/example/g1/low_level/g1_low_level_example.py, Kp/Kd lists). The control
period equals the model timestep, 0.002 s (that example's control_dt_). tau_ff is optional
gravity compensation (see below).

LIMITATIONS, read before use
  * Nothing here balances the humanoid. Without a balance or locomotion policy, G1 on a floating
    base falls over (verified: pelvis 0.79 m → 0.20 m in 2 s). So by default the pelvis is FIXED
    to the world and lifted `lift_m` above the standing height, like a robot hanging on a
    gantry/stand. The free joint is removed via MjSpec; this is a true fixed base. (An earlier
    attempt re-pinned the free joint after every step. That puts the robot in free fall within
    each step and hides gravity from the joints, so don't do that.)
  * Upper-body gestures are physically simulated (arm dynamics, gravity, torque limits); whole-body
    balance, foot contact forces and walking are NOT.
  * With Unitree's PD gains alone, gravity makes joints sag (e.g. waist roll 0.46 rad, shoulder
    roll 0.11 rad = gravity torque / kp; the same "d/kp" offset as chapter 1). The real robot's
    firmware/high-level controller deals with this. Here `gravity_comp=True` adds the model's
    bias torque (gravity + Coriolis, from data.qfrc_bias) as tau_ff, i.e. the feed-forward `tau`
    field of a LowCmd_ motor command.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from .joints import JointInfo, inspect_joints

ROOT = Path(__file__).resolve().parents[2]
G1_SCENE = ROOT / "sdk/unitree_mujoco/unitree_robots/g1/scene.xml"
G1_STAND_HEIGHT = 0.793  # m, pelvis z in g1_29dof.xml

# Unitree g1_low_level_example.py: legs ×2, waist ×3, arms ×2 (7 each)
G1_KP = np.array([60, 60, 60, 100, 40, 40] * 2 + [60, 40, 40] + [40] * 14, dtype=float)
G1_KD = np.array([1, 1, 1, 2, 1, 1] * 2 + [1, 1, 1] + [1] * 14, dtype=float)


def load_g1_model(scene: Path | str = G1_SCENE, fixed_base: bool = True, lift_m: float = 0.1):
    """Compile the vendor G1 scene; optionally remove the floating base and lift the pelvis."""
    scene = Path(scene)
    if not scene.exists():
        raise FileNotFoundError(f"{scene} missing. Run scripts/fetch_sdks.sh")
    if not fixed_base:
        return mujoco.MjModel.from_xml_path(str(scene))
    spec = mujoco.MjSpec.from_file(str(scene))
    pelvis = spec.body("pelvis")
    for j in list(pelvis.joints):  # 'floating_base_joint'
        spec.delete(j)
    pelvis.pos = [0.0, 0.0, G1_STAND_HEIGHT + lift_m]
    return spec.compile()


class G1MujocoSim:
    def __init__(
        self,
        scene: Path | str = G1_SCENE,
        fixed_base: bool = True,
        lift_m: float = 0.1,
        gravity_comp: bool = True,
    ):
        self.scene = Path(scene)
        self.fixed_base, self.lift_m, self.gravity_comp = fixed_base, lift_m, gravity_comp
        self.model = load_g1_model(scene, fixed_base, lift_m)
        self.data = mujoco.MjData(self.model)
        if self.model.nu != 29:
            raise ValueError(f"expected 29 actuators for G1 29-DoF, got {self.model.nu}")
        self.dt = float(self.model.opt.timestep)  # s
        self._joints = inspect_joints(self.model, self.data)
        self.joint_names = [j.name for j in self._joints]
        self._qadr = np.array([j.qpos_adr for j in self._joints])
        self._dadr = np.array([j.dof_adr for j in self._joints])
        self.lower = np.array([j.lower for j in self._joints])
        self.upper = np.array([j.upper for j in self._joints])
        self._ctrl_lo = self.model.actuator_ctrlrange[:, 0].copy()
        self._ctrl_hi = self.model.actuator_ctrlrange[:, 1].copy()
        self.kp, self.kd = G1_KP.copy(), G1_KD.copy()
        self.motor_enabled = np.ones(
            self.model.nu, dtype=bool
        )  # fault injection: False = no torque
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.q_des = np.zeros(self.model.nu)  # rad, model zero pose
        self.dq_des = np.zeros(self.model.nu)
        self.motor_enabled[:] = True

    @property
    def time(self) -> float:
        return float(self.data.time)

    @property
    def q(self) -> np.ndarray:
        return self.data.qpos[self._qadr].copy()

    @property
    def dq(self) -> np.ndarray:
        return self.data.qvel[self._dadr].copy()

    @property
    def pelvis_height(self) -> float:
        return float(self.data.body("pelvis").xpos[2])

    def joints(self) -> list[JointInfo]:
        return inspect_joints(self.model, self.data)

    # ---------------------------------------------------------------- control
    def set_targets(self, q_des: np.ndarray) -> None:
        q_des = np.asarray(q_des, dtype=float)
        if q_des.shape != (self.model.nu,) or not np.all(np.isfinite(q_des)):
            raise ValueError("q_des must be 29 finite values (rad)")
        self.q_des = np.clip(q_des, self.lower, self.upper)

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            # qfrc_bias is from the previous mj_step (positions are 1 step old; negligible).
            tau_ff = self.data.qfrc_bias[self._dadr] if self.gravity_comp else 0.0
            tau = tau_ff + self.kp * (self.q_des - self.q) + self.kd * (self.dq_des - self.dq)
            tau = np.where(self.motor_enabled, tau, 0.0)
            self.data.ctrl[:] = np.clip(tau, self._ctrl_lo, self._ctrl_hi)
            mujoco.mj_step(self.model, self.data)
        if not np.all(np.isfinite(self.data.qpos)):
            raise FloatingPointError("simulation diverged (non-finite qpos)")
