# A3 — Upright–Hanging Mode Switching

A3 implements a controller and state machine for lowering the robot from upright into a hanging configuration, driving while hanging, and returning to upright. It compares two swing-up strategies in the shared 3D MuJoCo closed-chain model: energy feedback and a prescribed quintic trajectory. Results are simulation evidence for the current shared parameter set; no hardware validation is claimed.

## Controller and model

The pitch state used by A3 is `s = [x, θ, ẋ, θ̇]`: `θ = 0` is upright and `θ = ±π` is hanging. Angle errors wrap to `[-π, π)`. The shared model supplies geometry, mass, inertia, actuator limits, and contact dynamics.

The swing-up energy controller uses the reduced pendulum energy

```text
E = ½ J θ̇² + m_p g d (cos θ − 1)
τ = −sat(k (0 − E) θ̇)
```

so wheel torque adds energy while the pendulum moves. A small directional bias near zero angular speed breaks the exact stationary hanging equilibrium. The alternative trajectory controller follows a fifth-order smooth angle trajectory from `π` to `0` over `T = 0.5, 0.8, 1.0, 1.5, or 3.0 s`, with velocity and acceleration feedforward plus feedback. Lowering uses a 1 s reverse quintic trajectory.

The local balance controllers are continuous-time LQR designs computed from the reduced wheel-pendulum model. The compact upright design uses `Q = diag(2, 200, 8, 5)`, `R = 1`; the hanging design uses `Q = diag(4, 400, 20, 40)`, `R = 1`. `results/A3_gains.json` records the resulting `K`, Riccati matrix `P`, and torque-bound value `c` for the available poses.

The controller runs against the full MuJoCo closed-chain and contact model. `FullModelInverse` copies the current `MjData`, perturbs three symmetric actuator channels (left/right B joints, left/right C joints, and combined wheel torque), finite-differences their effect on two mean hip accelerations and pitch acceleration, and solves for the requested torques. The calculation includes gravity, velocity forces, rotor inertia, wheel-motor reaction through `AO`, and current contacts. Normal control advances the simulation by applied torque; it does not pin the axle, weld the legs, or rewrite the integration state. Hip torque is limited to ±18 N·m and combined wheel torque to ±18 N·m before the shared speed-dependent motor envelope is applied. A differential wheel correction also damps yaw.

## Capture logic and state machine

The state machine is `upright → retract → lower → hang → prepare_swing → swing → catch → extend → upright`, with a `fault` exit for invalid state, excessive lateral displacement, or a phase timeout. Retraction and extension each use 1.5 s joint trajectories. The lower phase lasts 1 s and transfers to hanging control when the wrapped pitch error is below 5° and pitch rate below 0.4 rad/s. The hanging drive controller ramps its speed reference at no more than 0.5 m/s² and includes wheel-friction compensation.

At swing-up capture, A3 checks the compact-pose LQR value around a **moving** reference `[x, 0, ẋ, 0]`:

```text
eᵀ P e < 0.65 c,       c = τmax² / (K P⁻¹ Kᵀ)
```

Using the current position and speed matters: immediately after a successful flip, the robot may still be moving at about 0.6 m/s. A1.4 s quintic braking profile then updates the reference and adds acceleration-based pitch and wheel-torque feedforward. Requiring a zero-speed equilibrium at the capture instant would reject otherwise catchable flips.

The ellipsoid bounds requested torque for the corresponding linear feedback law. It does not prove stability of the nonlinear model with contact, saturation, and feedforward. A3 supplements it with closed-loop simulations and a 49-point attraction-region slice. The slice fixes `x = ẋ = 0`; it is neither a four-dimensional global region nor proof for every point on the plotted trajectories.

![A3 mode-switching state machine](results/A3_state_machine.png)

## Swing-up comparison

The comparison below reports full-model results for one nominal trial. Capture time is the time of LQR handoff, not the time when extension is complete. Axle travel is the range of world `x` over the run, including braking; it measures required forward/backward space, not accumulated path length. The hip torque column is the largest absolute value across four joints. “Without AO reaction” is an algebraic load decomposition, not a separate simulation; its peak may occur at a different time from the actual hip peak.

| Method | Capture (s) | Actual hip peak (N·m) | Without AO reaction (N·m) | Wheel total peak (N·m) | Axle range incl. braking (m) |
|---|---:|---:|---:|---:|---:|
| Energy feedback, 18 N·m wheel cap | 0.426 | 13.77 | 13.36 | 18.00 | 0.545 |
| Quintic, `T = 0.5 s` | 0.500 | 14.82 | 14.44 | 18.00 | 0.502 |
| Quintic, `T = 0.8 s` | 0.800 | 16.89 | 15.40 | 13.63 | 0.691 |
| Quintic, `T = 1.0 s` | 1.000 | 17.39 | 16.77 | 10.90 | 0.865 |
| Quintic, `T = 1.5 s` | 1.502 | 17.96 | 18.39 | 11.31 | 1.425 |
| Quintic, `T = 3.0 s` | 3.002 | 17.96 | 18.18 | 18.00 | 4.606 |

For the tested controller and model, energy feedback captures faster and with less travel than the 1 s trajectory; its actual hip peak is 13.77 N·m, rather than the 25 N·m estimated by the earlier reduced-model comparison. The 1 s trajectory remains the default and also meets the project’s nominal limits. Longer trajectories do not reduce whole-cycle peak torque monotonically because braking and extension add loads, and the 1.5 s and 3 s cases exceed the 1 m travel criterion.

![Swing-up strategy comparison](results/A3_strategy_comparison.png)

![Energy and phase traces](results/A3_energy_phase.png)

![Attraction-region slice](results/A3_attraction_region.png)

![Applied torque and braking](results/A3_torques_braking.png)

## Closed-loop results

The nominal demonstrations meet the selected project criteria:

| Check | Result |
|---|---:|
| 1 s trajectory capture | 1.000 s |
| Axle range including braking | 0.865 m |
| Actual hip peak | 17.39 N·m |
| Lowering overshoot | 8.48° |
| Settling below 5° after lowering trajectory | 1.706 s |
| Hanging drive mean speed / steady pitch error | 1.023 m/s / 0.30° |
| Full upright–hanging–upright cycle | extension complete at 15.008 s; stable at end of 22 s run |

![Lowering and hanging drive](results/A3_lower_hanging_drive.png)

The two swing-up methods were each run for 100 randomized trials with the same seeds (`0–99`). Initial pitch had 1° standard deviation and pitch rate had 0.05 rad/s standard deviation. Ground friction was sampled uniformly from 0.4–0.9, while mass and inertia were scaled together by a uniform factor from 0.9–1.1. The trials retained the shared motor-friction and rotor-inertia settings and did not add sensor noise.

| Method | Stabilized / 100 | Passed all swing-up criteria / 100 | Worst capture (s) | Maximum axle range (m) | Maximum actual hip torque (N·m) |
|---|---:|---:|---:|---:|---:|
| Quintic, `T = 1 s` | 100 | 100 | 1.000 | 0.890 | 18.00 |
| Energy feedback | 100 | 100 | 0.438 | 0.564 | 15.03 |

These are observed rates over 100 trials, not guarantees over all initial conditions or model uncertainty. Each standalone swing-up trial records 7 s, including capture, braking, and extension. Success requires capture, final pitch below 5°, final speed below 0.08 m/s, pitch rate below 0.15 rad/s, and no non-tire ground contact. The stricter acceptance metric also requires capture in under 2 s, axle range under 1 m, and actual hip torque no greater than 18 N·m. Raw CSV files retain the final residual speed; “stopped” uses the stated threshold, not exact zero speed.

![Monte Carlo swing-up results](results/A3_monte_carlo.png)

## Integration and files

`ModeSwitcher.step(obs, command)` returns joint torque, left/right wheel torque, and the current mode. Commands include `{'target': 'hang'}`, `{'v_ref': 1.0}`, and `{'target': 'upright'}`. When already hanging, `hang_drive_ctrl(obs, v_ref)` exposes the wheel-drive part used by A4. The default balance controller is local to A3; a compatible balance callback and matching `K/P` file can be supplied. The callback and `K/P` must describe the same feedback law so that the capture ellipsoid remains consistent.

| File | Purpose |
|---|---|
| `code/controllers.py` | Full-model inverse controller, LQR fallback, swing-up methods, state machine |
| `code/experiments.py` | Comparison trials, randomized trials, demonstrations, traces, event logs, and videos |
| `code/basin.py` | 49-point full-model attraction-region slice |
| `code/plot_results.py` | Plots and summary JSON from saved runs |
| `code/test_controllers.py` | Controller and trajectory checks |
| `results/A3_comparison.csv` | Nominal swing-up comparison |
| `results/A3_demos.csv` | Lowering, drive, swing-up, and cycle metrics |
| `results/A3_monte_carlo*.csv` | Per-trial randomized results |
| `results/A3_*_trace.csv`, `*_events.json` | Control-cycle traces and observed mode transitions |
| `results/A3_*.mp4` | Recorded MuJoCo demonstrations |

## Reproducing the results

From the repository root, install the A3 dependencies listed in [`code/requirements.txt`](code/requirements.txt), then run:

```powershell
python A3_Mode_Switching/code/experiments.py --suite compare
python A3_Mode_Switching/code/experiments.py --suite monte-carlo --method trajectory --trials 100 --workers 4
python A3_Mode_Switching/code/experiments.py --suite monte-carlo --method energy --trials 100 --workers 4
python A3_Mode_Switching/code/experiments.py --suite demos --video
python A3_Mode_Switching/code/basin.py
python A3_Mode_Switching/code/plot_results.py
```

The shared simulation and A3 result files use the current parameter and mass-budget model. Repeating these runs regenerates the traces, plots, JSON summaries, and videos in `results/`.
