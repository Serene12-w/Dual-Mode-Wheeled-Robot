# A4 — Three-Point-Support Stair Climbing

A4 climbs three steps with the robot inverted. The torso lid rests on a tread while the left and right wheels are lifted sequentially; the torso and the remaining wheel provide support during each transfer. The controller is evaluated in the shared 3D MuJoCo model with the project’s geometry, contacts, gravity, and motor limits. The results are simulation evidence, not hardware validation.

The validated stair cases are **150 mm rise / 300 mm tread** and **170 mm rise / 280 mm tread**. The 180/260 mm case is outside the current geometric envelope: its tread is about 15 mm shorter than the available wheel-support requirement.

## Planning, control, and contact checks

`planner.py` generates the K0 → K1a → K1b → K1c → K2 → K3 → K4 keyframes, quintic transitions, and five-bar inverse kinematics. `stair_sequence.py` tracks the joint references with torque control, gravity feedforward, wheel pitch feedback, contact gates, and pause/resume support. It initializes the closed-chain K0 pose once before simulation; it does not prescribe body or wheel positions during the climb.

The torso is biased 30 mm forward relative to the axle so a level body can maintain forward preload against the stair edge. Support establishment, left/right load transfer, and release are blended over 0.5 s quintics. The controller will not start a wheel lift until torso contact exceeds 5 N; if a contact gate remains unsatisfied for more than 5 s, the run reports failure. Roll feedback adjusts left and right leg-height targets in opposite directions, with each correction limited to 8 mm. Heading hold uses differential wheel torque only when both wheels are grounded. Sequential lifting is used because lifting both wheels together leaves the torso as the only support and the model falls backward by about 50–53°.

For 150/300 mm stairs, the torso support phase holds 6 N·m per wheel. For 170/280 mm stairs, the lifting phase allocates 8 N·m to the supporting wheel and 4 N·m to the moving wheel. The controller uses a 1 N·m minimum edge-preload request. Where the contact QP has a feasible solution, its wheel-torque feedforward is blended at 10%; otherwise the geometric feedforward remains active. A3’s hanging-drive interface is available for approach and for the final-platform handoff.

The physical integration step is `0.1 ms`; the controller period is `2 ms`. This smaller physics step reduces numerical contact chatter at the tire/stair edges. Real-time feedforward uses a conservative four-facet friction pyramid. The offline contact audit samples every 40 ms with a more accurate 16-facet inscribed pyramid and actuator torque limits. `contact_qp.py` solves a force-and-moment balance problem with unilateral normal forces, friction constraints, and wheel torque bounds. If OSQP is inconclusive, a linear-programming check tests feasibility under the same equilibrium constraints; results retain that distinction.

## Three-step validation results

The checked-in `A4_validated_*.json`, `.npz`, `.mp4`, and `A4_validation_*.png` files are full three-step runs using the original 40 s reference schedule, with a five-second pause on each level. A later `fast_sequential` schedule was run separately under `Integration/results/`; it completes each level in 22.5 s. These are distinct runs and use distinct result files.

| Stair (rise / tread) | Three steps | Peak hip torque (N·m) | Peak wheel torque (N·m) | Peak pitch / roll (°) | Effective contact lost | Pauses |
|---|---|---:|---:|---:|---:|---:|
| 150 / 300 mm | Yes | 10.23 | 14.75 | 0.855 / 0.313 | 0 control steps | 3 × 5 s |
| 170 / 280 mm | Yes | 9.83 | 14.63 | 0.742 / 0.421 | 0 control steps | 3 × 5 s |

The pause trials moved by at most 0.068 mm in any recorded body coordinate. The recording audit found the body inverted in all 3,501 frames for each case, maximum closed-loop constraint error of about 0.47 mm, and maximum soft-contact penetration below 0.86 mm. The maximum single-part contact force was 107.3 N for 150/300 and 97.1 N for 170/280.

![150/300 mm three-step validation](results/A4_validation_150_300.png)

![170/280 mm three-step validation](results/A4_validation_170_280.png)

The later fast-schedule integration results, with heading hold enabled, report 22.5 s per level for both stair sizes. Peak pitch deviation was 0.846° and 0.755°; peak yaw was 3.29° and 2.37°; peak hip torque was 11.73 N·m and 9.78 N·m; peak wheel torque was 14.79 N·m and 14.61 N·m, respectively. See [`stair_150_300_3rises_fast.json`](../Integration/results/stair_150_300_3rises_fast.json) and [`stair_170_280_3rises_fast.json`](../Integration/results/stair_170_280_3rises_fast.json).

## What the validation does not establish

The original “at least 20 mm support-polygon margin throughout” criterion is **not met** by the reported horizontal projection metric. Its minimum signed margins are −66.24 mm for 150/300 and −46.61 mm for 170/280. A horizontal convex-hull distance alone does not represent a multi-height contact set with forces acting in different directions, so the margin is reported as a diagnostic rather than a complete 3D stability test.

The offline 16-facet contact audit found feasible static force/torque allocations at 3,496 of 3,501 samples for each stair case. Five samples were independently confirmed infeasible by the LP check. Therefore the dynamic climb succeeds under the simulated trajectory and actuator limits, but the run is **not proven quasi-static or statically feasible at every instant**. The 20 mm projected-margin and all-sample static-feasibility acceptance flags remain false in the JSON results.

The 170/280 final-platform transfer is a separate unresolved case. In the horizontal inverted K3 pose, the center-of-mass projection is 7.43 mm behind the stair nose, 27.43 mm short of the requested 20 mm forward margin. Moving the torso another 20–30 mm forward would require an axle pose outside the current leg workspace (`x ≈ 0.370 m`). For 150/300, a `top_landing` trial added a sensor-based virtual stop after each wheel reached the platform and handed control to A3; it completed with 4.54° peak yaw and 6.73° peak pitch deviation. The equivalent 170/280 transfer still failed, reaching 58.5° pitch deviation. These platform results are in `Integration/results/stair_*_landing_*.json` and are not part of the standard three-step validation above.

![Top-platform and load-strategy comparisons](results/A4_strategy_comparison.png)

The current claim is limited to the two tested stair dimensions and the recorded simulation model. The team did not implement or simulate a jumping controller, so this work makes no torque or performance comparison against jumping.

## Posture correction and platform behavior

Moving the hanging torso reference 30 mm forward makes its gravity moment compatible with the forward edge preload. In the recorded posture comparison, peak pitch deviation fell from 12.83° to 0.83° for 150/300 and from 12.83° to 0.74° for 170/280. Roll feedback and earlier balance feedback after both wheels reach the tread further reduce attitude excursions.

The ordinary stair riser provides a wall reaction while a wheel is being transferred. A flat top platform has no next riser, so a wheel can roll forward and yaw the robot when it is the only wheel on the platform. The separate 150/300 top-landing fix uses a virtual position stop (400 N·m/m and 40 N·m·s/m) based on wheel encoder, body pitch, and five-bar joint angle; each wheel moves 60 mm farther onto the platform before A3 takes over. This is a simulation-specific transition aid, not a mechanical stop.

![Posture before and after the reference change](results/A4_posture_comparison.png)

## Main artifacts

| Path | Contents |
|---|---|
| `code/planner.py` | Keyframes, quintic interpolation, five-bar inverse kinematics |
| `code/stair_sequence.py` | Torque controller, contact gates, sequential lift, pause/resume, timing schedules |
| `code/contact_qp.py` | Contact-force and actuator-torque static balance solver |
| `code/validate_stairs.py` | Three-step simulation and saved control-cycle measurements |
| `code/certify_contacts.py` | Higher-resolution friction-cone feasibility audit |
| `code/audit_recording.py` | Inversion, loop-closure, and contact-penetration audit |
| `code/check_k3_margin.py` | Final K3 geometric margin check |
| `code/compare_posture.py`, `code/tune_posture.py` | Posture comparison and tuning record |
| `results/A4_validated_*.mp4` | Recorded full-model stair runs |
| `results/A4_validated_*.npz` | Per-control-period measurements and replay states |
| `results/A4_qp_*.json` | Contact QP status, forces, torques, and residuals |
| `results/A4_explanation.md` | Detailed acceptance record and metric definitions |
| `results/A4_keyframes.csv`, `A4_data_schema.json` | Keyframe table and recorded-array field definitions |

## Reproducing the A4 runs

From the repository root, create the project environment and install A4 dependencies. Then run `run_all.bat` from Windows PowerShell; it regenerates validation, contact audits, plots, recording audit, geometry check, and delivery package, and overwrites the corresponding files in `results/`.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r A4_Stair_Climbing/requirements.txt
.\A4_Stair_Climbing\run_all.bat
```

The standalone stair validation can also be run for one geometry with:

```powershell
.\.venv\Scripts\python.exe A4_Stair_Climbing/code/validate_stairs.py --terrain 150_300
.\.venv\Scripts\python.exe A4_Stair_Climbing/code/validate_stairs.py --terrain 170_280
```
