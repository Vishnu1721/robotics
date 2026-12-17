"""Joint inspection for any MuJoCo model: names, indices, positions, limits, velocities.

Units: positions and limits in rad (hinge joints), velocities in rad/s, actuator force in N·m.
"Index" is the actuator (= motor) index. For Unitree G1 it matches the LowCmd_/LowState_
motor order documented in sdk/unitree_mujoco/unitree_robots/g1/g1_joint_index_dds.md.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import mujoco
import numpy as np

_JOINT_TYPES = {0: "free", 1: "ball", 2: "slide", 3: "hinge"}


@dataclass(frozen=True)
class JointInfo:
    index: int  # actuator / motor index
    name: str  # MuJoCo joint name
    actuator: str  # MuJoCo actuator name
    joint_id: int  # MuJoCo joint id
    qpos_adr: int  # address in data.qpos
    dof_adr: int  # address in data.qvel
    type: str  # hinge / slide
    limited: bool
    lower: float  # rad
    upper: float  # rad
    position: float  # rad
    velocity: float  # rad/s
    actuator_force: float  # N·m (last applied)
    ctrl_min: float  # N·m (actuator torque range)
    ctrl_max: float

    @property
    def range_fraction(self) -> float:
        """Where the joint sits inside its range: 0 = lower limit, 1 = upper limit."""
        if not self.limited or self.upper <= self.lower:
            return math.nan
        return (self.position - self.lower) / (self.upper - self.lower)

    @property
    def near_limit(self) -> bool:
        f = self.range_fraction
        return not math.isnan(f) and (f < 0.05 or f > 0.95)

    def as_dict(self) -> dict:
        d = asdict(self)
        d["range_fraction"] = self.range_fraction
        d["near_limit"] = self.near_limit
        return d


def inspect_joints(model: mujoco.MjModel, data: mujoco.MjData) -> list[JointInfo]:
    """Actuated joints in actuator order (one entry per joint-transmission actuator)."""
    out: list[JointInfo] = []
    for a in range(model.nu):
        if model.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT:
            continue
        jid = int(model.actuator_trnid[a, 0])
        jnt = model.joint(jid)
        qadr, dadr = int(jnt.qposadr[0]), int(jnt.dofadr[0])
        out.append(
            JointInfo(
                index=a,
                name=jnt.name,
                actuator=model.actuator(a).name,
                joint_id=jid,
                qpos_adr=qadr,
                dof_adr=dadr,
                type=_JOINT_TYPES.get(int(jnt.type[0]), "?"),
                limited=bool(model.jnt_limited[jid]),
                lower=float(model.jnt_range[jid, 0]),
                upper=float(model.jnt_range[jid, 1]),
                position=float(data.qpos[qadr]),
                velocity=float(data.qvel[dadr]),
                actuator_force=float(data.actuator_force[a]),
                ctrl_min=float(model.actuator_ctrlrange[a, 0]),
                ctrl_max=float(model.actuator_ctrlrange[a, 1]),
            )
        )
    return out


def unactuated_joints(model: mujoco.MjModel) -> list[tuple[int, str, str]]:
    """(joint_id, name, type) for joints without an actuator, e.g. G1's floating base."""
    actuated = {int(model.actuator_trnid[a, 0]) for a in range(model.nu)}
    return [
        (j, model.joint(j).name, _JOINT_TYPES.get(int(model.jnt_type[j]), "?"))
        for j in range(model.njnt)
        if j not in actuated
    ]


def format_joint_table(
    joints: list[JointInfo], name_filter: str | None = None, degrees: bool = False
) -> str:
    """Fixed-width table. name_filter: case-insensitive substring (e.g. 'right', 'arm', 'knee')."""
    rows = [j for j in joints if not name_filter or name_filter.lower() in j.name.lower()]
    conv = math.degrees if degrees else (lambda v: v)
    unit = "deg" if degrees else "rad"
    vunit = "deg/s" if degrees else "rad/s"
    header = (
        f"{'idx':>3}  {'joint':<28} {'pos ' + unit:>10} {'vel ' + vunit:>11} "
        f"{'lower':>8} {'upper':>8} {'range%':>6} {'torque N·m':>10}"
    )
    lines = [header, "-" * len(header)]
    for j in rows:
        frac = j.range_fraction
        flag = " !" if j.near_limit else ""
        lines.append(
            f"{j.index:>3}  {j.name:<28} {conv(j.position):>10.4f} {conv(j.velocity):>11.4f} "
            f"{conv(j.lower):>8.3f} {conv(j.upper):>8.3f} "
            f"{'' if np.isnan(frac) else f'{frac * 100:5.1f}':>6} {j.actuator_force:>10.3f}{flag}"
        )
    lines.append(f"{len(rows)} of {len(joints)} actuated joints shown ('!' = within 5% of a limit)")
    return "\n".join(lines)
