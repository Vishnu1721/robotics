# Chapter 1: Simulated robot fundamentals

Code: [`practice/chapter1/`](../practice/chapter1) · Tests: `tests/test_chapter1_*.py` (79 tests)
**Simulation only.** No hardware, network, DDS or SDK imports (a test checks this via the AST).
"Motor commands" are floats applied to a numerical joint model.

```bash
uv sync --extra sim --extra unitree --extra viz            # viz = matplotlib
uv run python -m practice.chapter1.demo                    # figures → practice/chapter1/output/
uv run python -m practice.chapter1.demo --show             # also open plot windows
uv run pytest tests/test_chapter1_*.py -v
```

## Units

Radians are used everywhere internally. Degrees appear only at human-facing edges
(`TwoLinkArm.set_angles_deg`, `get_status()["…"]["position_deg"]`, plot titles).

| Quantity | Unit | Quantity | Unit |
|---|---|---|---|
| joint angle q | rad | torque u, disturbance d | N·m |
| joint velocity q̇ | rad/s | inertia I | kg·m² |
| link length, x, y | m | damping b | N·m·s/rad |
| time t, dt | s | gains kp / ki / kd | N·m/rad · N·m/(rad·s) · N·m·s/rad |

## Modules

| File | Contents |
|---|---|
| `arm.py` | `TwoLinkArm` (geometry, joint limits, FK, Jacobian), `JointLimits`, `wrap_angle` |
| `ik.py` | `solve_ik` (analytic, two elbow branches), `UnreachableTargetError`, `closest_reachable_point` |
| `control.py` | `JointPlant` (simulated joint), `PIDController` (P = PID with ki = kd = 0), `simulate`, `JointPositionController` |
| `robot.py` | `MockRobot`: `move_joints`, `move_to`, `home`, `wave`, `get_status`; `TrackingLog` |
| `plotting.py` | FK, IK, step-response, tracking and wave-path figures (Matplotlib) |
| `demo.py` | Generates all figures plus `summary.json` |

## 1. Two-link arm and forward kinematics (`arm.py`)

Default arm: l1 = 0.30 m, l2 = 0.25 m; shoulder limits [−π, π] rad, elbow limits [−2.8, 2.8] rad.
The shoulder angle q1 is measured from +x (counter-clockwise positive). The elbow angle q2 is
relative to link 1 (0 = straight).

```
elbow  = (l1·cos q1,                 l1·sin q1)
effector = elbow + (l2·cos(q1+q2),   l2·sin(q1+q2))
```

`set_angles(q1, q2)` rejects NaN/inf and out-of-limit values (`JointLimitError`) and leaves the
state unchanged. `jacobian()` returns ∂(x,y)/∂(q1,q2) in m/rad; it is checked against finite differences.

**Workspace.** The reachable distance from the base is r(q2) = √(l1² + l2² + 2·l1·l2·cos q2),
independent of q1. `reach_max` and `reach_min` evaluate this at the elbow angle closest to 0 and
the most folded elbow angle *allowed by the limits*. For the default arm that is **0.550 m and
0.106 m**. The textbook |l1 − l2| = 0.05 m only applies if the elbow can fold to ±π. (This was a
bug in my first version, caught by the random round-trip IK test.)

![FK](../practice/chapter1/output/01_forward_kinematics.png)

## 2. Inverse kinematics with unreachable targets (`ik.py`)

Closed form via the law of cosines:

```
cos q2 = (x² + y² − l1² − l2²) / (2·l1·l2)
q2     = atan2(±√(1 − cos² q2), cos q2)        + → "down" branch, − → "up" branch
q1     = atan2(y, x) − atan2(l2·sin q2, l1 + l2·cos q2)
```

Decision order:
1. **Non-finite target** → `ValueError`.
2. **Outside the annulus** [reach_min, reach_max]: with `strict=True` (default) raise
   `UnreachableTargetError` with `.target` and `.closest` (the radial projection onto the annulus).
   With `strict=False`, solve for the closest point and return `IKResult(reachable=False, error=<m>)`.
3. Try the **preferred elbow branch**, then the other. Use the first one within joint limits.
4. If both branches violate limits (e.g. a narrow shoulder range): strict raises, non-strict
   returns clamped angles with `reachable=False`.

`MockRobot.move_to` always uses strict mode. An unreachable target returns a failed
`ActionResult` **and the robot does not move**.

Demo results (default arm):

| Target (m) | Reachable | q (rad) | Error (m) |
|---|---|---|---|
| (0.35, 0.20) | ✅ | (−0.148, 1.504) | 0 |
| (−0.20, 0.30) | ✅ | (1.404, 1.721) | 0 |
| (0.00, 0.54) | ✅ | (1.397, 0.384) | 0 |
| (0.70, 0.30) | ❌ beyond 0.55 m | (0.405, 0.000) → closest point | 0.212 |
| (0.02, 0.01) | ❌ inside 0.106 m | (−0.451, 2.800) → closest point | 0.083 |

![IK](../practice/chapter1/output/02_inverse_kinematics.png)

## 3. Closed-loop joint position control (`control.py`)

**Plant (one joint):** `I·q̈ = sat(u) − b·q̇ + d`, with I = 0.05 kg·m², b = 0.1 N·m·s/rad,
|u| ≤ 5 N·m, and an optional constant load d. Integration is semi-implicit Euler at dt = 1 ms
(1 kHz, the same order as real joint loops). Hard stops clamp q and zero q̇.

Simplifications, on purpose for chapter 1: joints are **decoupled**, there is no gravity model
(the constant `d` stands in for it), and there is no motor electrical model or sensor noise.

**Controller:** `PIDController` outputs torque:

```
u = kp·e + ki·∫e dt + kd·D,   e = target − measured
```
- **Output clamp** ±`output_limit`, plus **anti-windup** by conditional integration (the integrator
  freezes while saturated in the direction of the error).
- **Derivative** on the *measurement* (default) means no kick on setpoint steps. On the *error*
  (`derivative_on="error"`) gives better tracking of smooth moving targets. An optional low-pass
  filter `derivative_tau` (s) smooths it.
- A P controller is `PIDController(kp)`.

### P vs PID: step of 1 rad with load d = −0.5 N·m (`03_p_vs_pid_step.png`)

Same kp = 5 N·m/rad for both. PID adds ki = 10, kd = 0.5.

| Metric | P | PID |
|---|---|---|
| Steady-state error | **0.102 rad** (theory d/kp = 0.100) | **≈ 0** (< 1e-6 rad) |
| Overshoot | 59 % | 24 % |
| Settling time (2 %) | never (ζ = 0.1, still ringing at 6 s) | 0.88 s |
| IAE (∫\|e\|dt) | 0.95 rad·s | 0.23 rad·s |

Why: with P only, equilibrium needs kp·e = −d, so a constant load *always* leaves e = d/kp. The
integral term accumulates until it supplies the load torque itself. The derivative term adds
damping: ζ = (b + kd)/(2√(kp·I)) rises from 0.1 to 0.6.

![P vs PID](../practice/chapter1/output/03_p_vs_pid_step.png)

### Robot gains
`MockRobot` uses stiffer gains, `ROBOT_PID_GAINS` = kp 20, ki 30, kd 1.5, derivative on error
(ωn = 20 rad/s, ζ ≈ 0.8; Routh-stable). Targets are generated with **minimum-jerk** profiles
(s = 10τ³ − 15τ⁴ + 6τ⁵), so there are no steps to kick on. On a *raw* step, these gains give 9 %
overshoot and settle in ~1.1 s because the integral leaves a slow tail (~0.6 s time constant).
That's acceptable, and it's why actions include a `settle` hold.

## 4. Mock high-level actions (`robot.py`)

| Call | Behaviour |
|---|---|
| `move_joints(q1, q2, duration=1.5, settle=0.5)` | min-jerk path to the target in rad, then hold. Fails without moving if out of limits / non-finite |
| `move_to(x, y, prefer="down")` | strict IK → `move_joints`. Fails without moving if unreachable |
| `home()` | `move_joints(0, 0)` |
| `wave(cycles=3, amplitude=0.4, frequency=1.0, pose=(1.2, 0.8))` | raise to pose, elbow = pose₂ + env(t)·A·sin(2πft), then return. `env` is a smooth min-jerk fade-in/out. Fails if pose ± A exceeds limits |
| `get_status()` | JSON-serialisable dict: `mode="sim"`, `hardware_connected=False`, sim time (s), per-joint position (rad and °), velocity (rad/s), target and error (rad), end effector (m), last action, units |

Every action returns an `ActionResult(success, message, duration_s, final_error_rad, log)`.
Success means the final tracking error ≤ 0.01 rad. `log` is a `TrackingLog` of target and actual
for both joints, used for the target-vs-actual plots.

Demo results: `move_to(0.30, 0.30)` succeeds with a final error of 0.0003 rad (end effector at
(0.29997, 0.29990) m). `move_to(1.0, 1.0)` fails with "beyond max reach [0.1057, 0.5500] m".
`wave(3)` succeeds; max swing lag is 0.058 rad (3.3°) at 1 Hz, and the arm ends back at its start pose.

*Design note:* the first wave used a linear amplitude ramp. Its kink at a sine peak made a
target-velocity step of A/ramp ≈ 1.6 rad/s and a visible error spike. The min-jerk envelope
removed it (max error 0.074 → 0.058 rad).

![move_to](../practice/chapter1/output/04_move_to_tracking.png)
![wave](../practice/chapter1/output/05_wave_tracking.png)
![wave path](../practice/chapter1/output/06_wave_path.png)

(Images are generated locally by the demo; `practice/**/output/` is gitignored.)

## 5. Tests (79)

| File | Covers |
|---|---|
| `test_chapter1_kinematics.py` (36) | FK known poses, elbow position, degree helper, limits, NaN/inf, Jacobian vs finite differences, `wrap_angle`, IK round-trip on 400 random targets (both branches), mirror branches, boundary, unreachable outer/inner (strict and closest point), elbow-limited inner radius, branch fallback, limit-violating targets |
| `test_chapter1_control.py` (21) | plant rest, saturation, terminal velocity = u/b, hard stop, invalid inputs; P = kp·e, clamp, anti-windup, no derivative kick, reset; P converges without load, **P error = d/kp under load**, **PID ≈ 0 error**, PID beats P on overshoot and IAE, robot gains, determinism, two-joint controller |
| `test_chapter1_robot.py` (22) | min-jerk, move/limits/no-move-on-failure, move_to reachable/unreachable, load, wave (amplitude, 3 peaks, returns home, single history entry), invalid wave args, home, `get_status` (units, JSON, plain floats, FK consistency), **no hardware/network imports**, all 6 figures render |

## Limitations / next steps
- Decoupled joints with no gravity or Coriolis terms. Next: full 2-link dynamics (M(q)q̈ + C + G)
  with computed-torque / gravity-compensation feed-forward.
- No sensor noise, encoder quantisation or latency. Next: add them and see how kd/filtering react.
- `wave()` uses feedback only, so it lags about 4% of amplitude at 1 Hz. Velocity feed-forward
  would remove most of the lag.
