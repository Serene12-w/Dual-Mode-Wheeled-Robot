# A1 — Mechanism Design and Model Validation

A1 checks whether the V2 wheel-leg geometry can support the project’s motions, how its five-bar legs transmit motion and force, and whether the selected motors have margin in the recorded simulation tasks. The analysis combines a planar analytical model with the shared 3D MuJoCo model. These are simulation and design checks; no hardware validation is claimed.

## Design at a glance

| Parameter | V2 value |
|---|---:|
| Five-bar base spacing, `BC` | 110 mm |
| Upper link length, `BA = CD` | 190 mm |
| Lower link length, `AO = DO` | 240 mm |
| Wheel radius | 300 mm |
| Suspension travel about stand pose | ±60 mm |

The geometry is a compromise across inversion clearance, stair reach, compact-pose reach, and leg transmission quality. With the other design dimensions held fixed, the constraint map places V2 inside the feasible region. The tightest margins are the ±60 mm suspension condition-number criterion (4 mm of lower-link-length margin) and the 170 mm stair reach (10 mm of wheel-radius margin).

The shared parameter source is [`Robot_Parameters_V2.json`](../00_Shared/Robot_Parameters_V2.json). The common MuJoCo model and simulation interface are in [`00_Shared/model/`](../00_Shared/model/) and [`v2sim.py`](../00_Shared/v2sim.py).

## Five-bar kinematics and force transmission

In one leg’s body-fixed plane, let `B` and `C` be the hip pivots, `A` and `D` the upper-link endpoints, and `O` the wheel axle. For joint angles `qB`, `qC`, upper-link length `L`, and lower-link length `ℓ`:

```text
B = (−b/2, 0)                  C = (b/2, 0)
A = B + L[cos(qB), sin(qB)]   D = C + L[cos(qC), sin(qC)]
|O − A| = ℓ                   |O − D| = ℓ
```

The forward solution is the lower intersection of circles centered at `A` and `D`; inverse kinematics solves the two link triangles. During inversion, the same leg equations apply after rotating the world axle position into the body frame. A1 samples this geometry over the stand, suspension, compact, hanging, and stair-keyframe poses.

Differentiating the two lower-link length constraints gives the velocity map:

```text
H Ȯ = K q̇,       Jv = H⁻¹K,       Ȯ = Jv q̇
```

The transpose maps an axle force to hip torques by virtual work, `τhip = Jvᵀ F`. The wheel-motor stator is attached to link `AO`, so wheel torque also produces a joint reaction. The analysis includes it through the angular Jacobian of `AO`:

```text
τjoint = Jvᵀ F + Jω,AOᵀ τwheel
```

For static loading, each link’s weight is included at its own center of mass before applying virtual work. Treating the entire leg weight as a force at `O` overpredicts the stand-pose joint torque: 6.93 N·m versus 6.57 N·m in the detailed calculation.

At the stand pose, the calculated axle Jacobian is:

```text
Jv = [[ 0.1195,  0.1195],
      [−0.1534,  0.1534]] m/rad
```

## Geometry checks and design trade-offs

The constraint map varies lower-link length `ℓ` and wheel radius while holding `L = 190 mm` and `BC = 110 mm` fixed. It combines five checks: elbow clearance during inversion, body and motor sweep inside the wheel envelope, 170 mm stair reach, compact-pose reach, and transmission quality through the ±60 mm suspension stroke. For the stroke check, `cond(Jv) ≤ 2` is the chosen design target; it is a project criterion, not a universal singularity threshold.

![V2 workspace and Jacobian condition number](results/A1_workspace_condition.png)

![V2 geometry constraint map](results/A1_constraint_map.png)

For V2 (`ℓ = 240 mm`, wheel radius `r = 300 mm`), the map reports approximately 20 mm elbow-clearance margin, 40 mm body/motor sweep margin, 10 mm stair-reach margin, and 60 mm compact-reach margin. The stroke criterion requires `ℓ ≥ 236 mm`, leaving 4 mm. V1 (`ℓ = 300 mm`, `r = 230 mm`) lies outside the elbow-clearance region and cannot complete the modeled inversion sweep.

The sampled kinematic checks found:

| Check | Result |
|---|---:|
| Inverse-to-forward kinematics closure, 2,000 random axle points | `3.3 × 10⁻¹⁶ m` maximum |
| Analytic Jacobian versus centered finite differences | `3.8 × 10⁻¹⁰ m/rad` maximum |
| `cond(Jv)` at stand / compact / hang | 1.28 / 5.99 / 3.80 |
| `cond(Jv)` over the ±60 mm stand stroke | 1.00–1.86 |
| Static hip torque at stand / hang | 6.568 / 9.404 N·m |

One stair pose deserves special attention. The 32 extracted stair keyframes remain within the used joint ranges, but the A4 `K1a` body-lift pose reaches `cond(Jv) = 8.15`, above the general design check of 6 used in the analysis. The other keyframes are between 1.45 and 4.12. The MuJoCo run completed this pose with about 10 N·m peak joint torque, but the folded configuration has less transmission margin; reducing the lift from 60 mm to around 50 mm and rechecking the geometry is a reasonable next design check.

## Reduced dynamics and shared-model cross-checks

The analytical dynamics checks are intentionally limited. They use reduced planar pendulum models for upright divergence and hanging oscillation; a separate nine-coordinate Lagrangian dynamics implementation is not part of the delivered A1 code. The shared 3D MuJoCo model is used for the nonlinear closed-chain simulations and cross-checks.

| Quantity | Reduced-model result | MuJoCo check |
|---|---:|---:|
| Upright open-loop divergence rate | 7.00 s⁻¹ | 6.78 s⁻¹ |
| Hanging oscillation, wheels free | 1.162 Hz | 1.143 Hz |
| Hanging oscillation, axle fixed | 1.013 Hz | 0.994 Hz |

These comparisons check signs and parameter consistency around the stated poses. They do not validate every large-motion dynamic effect or replace the full model.

## Motor review from project simulations

[`A1_motor_review.md`](results/A1_motor_review.md) and [`A1_motor_review.csv`](results/A1_motor_review.csv) aggregate recorded A2, A3, and A4 MuJoCo traces. Peak and RMS values below are the largest across the corresponding hip or wheel motors. AK10-9 hip motors are rated at 18 N·m continuous and 53 N·m peak. AK80-9 wheel-motor peak availability is reduced with speed; its model uses 22.0 N·m at low speed, 20.54 N·m at 159 rpm, and 12.58 N·m at 318 rpm.

| Simulation task | Hip peak / RMS (N·m) | Wheel peak / RMS (N·m) | Wheel speed / available peak |
|---|---:|---:|---:|
| Stand, 10 N·s push | 9.42 / 6.50 | 7.03 / 1.04 | 0 rpm / 22.0 N·m |
| Flat, 0 → 5 m/s → stop | 8.79 / 6.59 | 2.87 / 0.95 | 159 rpm / 20.54 N·m |
| Flat acceleration to 10 m/s | 8.79 / 7.00 | 2.89 / 1.41 | 318 rpm / 12.58 N·m |
| Rough road, 5 m/s with skyhook | 12.51 / 7.12 | 2.48 / 1.21 | 159 rpm / 20.54 N·m |
| Retract and lower to hang | 12.13 / 9.13 | 4.56 / 1.05 | 21 rpm / 22.0 N·m |
| Hanging drive at 1 m/s | 13.22 / 9.29 | 1.82 / 0.77 | 38 rpm / 22.0 N·m |
| 1 s swing-up trajectory and catch | 17.39 / 8.65 | 5.45 / 1.50 | 27 rpm / 22.0 N·m |
| Stairs, 170 mm rise / 280 mm run, 3 rises | 9.83 / 6.47 | 14.63 / 5.34 | 3 rpm / 22.0 N·m |
| Stairs, 150 mm rise / 300 mm run, 3 rises | 10.23 / 6.28 | 14.75 / 5.13 | 3 rpm / 22.0 N·m |

In these traces, hip RMS torque remains below the 18 N·m continuous rating, and wheel RMS remains below 9 N·m. Swing-up has the largest hip peak at 17.39 N·m; the stair runs have the largest wheel peaks at 14.63–14.75 N·m. At 10 m/s, wheel speed reduces available peak torque, but the recorded flat-ground demand is 2.89 N·m. The review is based on the available simulated traces, not a motor bench test. Joint motor speeds were not retained in all logs, so this table does not certify the AK10 speed envelope.

## Model scope and limitations

- The planar five-bar analysis does not model lateral motion, steering, tire slip, or wheel-ground contact dynamics.
- Its transmission and constraint checks sample defined poses and paths; the `K1a` stair pose is a known high-condition-number case.
- The reduced pendulum checks cover local upright and hanging behavior. Large motions are assessed in the shared MuJoCo model, whose results remain simulation evidence.
- Link mass and inertia values come from the shared parameter set. Replacing the current mass budget with final CAD-derived properties remains an update to verify.
- No hardware performance or safety claim is made from these results.

## Reproducing the A1 analyses

Run from the repository root after installing the common Python environment described in the top-level README:

```powershell
python A1_Design_and_Model/code/a1_analysis.py
python A1_Design_and_Model/code/motor_review.py
```

`a1_analysis.py` writes [`A1_kinematics.json`](results/A1_kinematics.json) and regenerates the workspace and constraint figures. `motor_review.py` rebuilds the Markdown/CSV summary from the project simulation results already present in the repository.
