# A2 — Upright Balance and Active Suspension

A2 develops the wheel-balance and active-leg controllers for upright travel. The wheel loop stabilizes body pitch and tracks speed; the two five-bar legs reduce vertical vibration, help control roll, and protect the suspension stroke. All results below are from simulation.

## Scope

The upright robot behaves as a wheel-driven inverted pendulum. The center of mass is above the axle, and the linearized upright model has an open-loop divergent mode of about `+7.0 s⁻¹`. The robot is underactuated: the wheel motors provide one total drive torque for the coupled pitch and translation dynamics.

A2 addresses two control problems:

| Loop | Main objective | Controller |
|---|---|---|
| Wheel drive | Upright balance, axle position, and speed | Four-state gain-scheduled LQR; cascaded PI–PD comparison |
| Active legs | Vertical vibration isolation and roll response | IMU-based leg feedback, impedance, and skyhook damping |

The shared robot model, parameters, and simulation interface live under `00_Shared/`. A2 uses the full 3D MuJoCo model for validation and a four-state wheel-pendulum model for LQR design and sensitivity studies.

## Wheel balance and speed control

### Four-state LQR

The balance state is

`s = [x, θ, ẋ, θ̇]`

where `x` is axle position and `θ` is body pitch. Around each leg height, the simplified model is linearized as `ṡ = As + Bτ`, where `τ` is the total wheel torque.

The nonlinear four-state study holds the leg geometry fixed at one operating point. It reflects wheel inertia into the translating mass and models the pitch/translation coupling with a two-coordinate mass matrix:

```text
m_eff = m_w + I_w/r² + m_p                 J_p = I_p + m_p d²

M(θ) = [[m_eff,       m_p d cos(θ)],
        [m_p d cos(θ), J_p          ]]

M(θ) [ẍ, θ̈]ᵀ = [τ/r + m_p d sin(θ) θ̇² + F_push,
                  m_p g d sin(θ) − τ + d cos(θ) F_push]ᵀ
```

Here `d` is the center-of-mass distance above the axle, not geometric leg stroke. The model uses `d` and pitch inertia from `00_Shared/Robot_Parameters_V2.json`; intermediate inertias between compact and stand poses are linearly interpolated. It retains nonlinear pitch terms, but omits changing leg dynamics, wheel slip, friction, motor dynamics, and sensor noise. The RK4 study uses a 2 ms step.

At the stand pose (`d = 0.266478 m`, `I_p = 0.146899 kg·m²`), linearization about `θ = θ̇ = 0` gives:

```text
A = [[0, 0,  1, 0],
     [0, 0,  0, 1],
     [0, -6.1878, 0, 0],
     [0, 49.0217, 0, 0]]
B = [0, 0, 0.53665, -2.89316]ᵀ
```

The open-loop unstable pole is `+7.0016 s⁻¹`. With the project’s sign convention, positive wheel torque accelerates the axle forward and reduces positive forward pitch.

The controller uses five precomputed discrete LQR gains across the compact-to-upright leg-height range. It interpolates between nodes from the measured leg height at a 2 ms (500 Hz) control period:

`τ = clip(τ_ff − K(z)(s − s_ref), −18, 18) N·m`

Acceleration feedforward sets both the steady wheel torque and the forward pitch reference. At the stand pose, the simplified model predicts that `0.5 m/s²` acceleration requires about `2.92 N·m` and `9.9°` of forward pitch.

The speed reference uses `s_ref = [x_ref, θ_ref, v_ref, 0]`. Under constant acceleration `a`, the feedforward values are computed from the reduced model as:

```text
m_a = m_w + I_w/r² + m_p
τ_ff = r m_a a
θ_ff = atan(a/g) + asin(τ_ff / (m_p g d √(1 + (a/g)²)))
```

This predicts `τ_ff = 2.916 N·m`, `θ_ff = 9.87°` at `0.5 m/s²` in the stand pose. If the pitch reference is limited to `±12°`, the reduced model estimates a constant-acceleration limit of about `0.608 m/s²` at stand and `0.253 m/s²` in the compact pose.

The LQR is used because pitch and translation are coupled through the same wheel input. A single full-state feedback law accounts for axle position, pitch, and both rates. A cascaded PI–PD controller provides a comparison baseline. In one nominal simplified-model comparison, the PI–PD controller had lower late-run speed error; the results do not establish that either controller is universally better.

### Why these weights?

The current baseline is `Q = diag(1, 100, 1, 1)` and `R = 1`. Pitch has the largest finite state weight because keeping the body upright is the primary objective. Position, linear velocity, and pitch rate remain in the cost, while `R` penalizes wheel-torque use. Since these state variables have different units, the numerical weights also encode the chosen scales: a `0.1 rad` pitch error contributes the same state cost as a `1 m` position error, `1 m/s` linear-speed error, or `1 rad/s` pitch-rate error.

The value is an engineering choice rather than a unique result from LQR theory. `code/sweep_lqr_weights.py` evaluates 25 combinations of pitch weight and torque weight in the stand-pose nonlinear model, using the same 8 s acceleration-and-push scenario. The generated data are in `results/A2_lqr_weight_sweep.json`.

Each sweep case accelerates from rest at `0.5 m/s²` to `1.5 m/s`, applies a forward `30 N` force for `0.1 s` at `t = 2 s` (`3 N·s` impulse), then holds speed. The total wheel torque is clipped to `±18 N·m`. This is a nominal stand-pose study, not a test of all five leg heights or of motor-speed limits, friction, slip, or sensor noise.

At fixed `R = 1`, the sweep gives:

| Pitch weight `qθ` | Peak pitch | Speed-error RMS | Position-error RMS | Peak wheel torque |
|---:|---:|---:|---:|---:|
| 25 | 12.460° | 0.126 m/s | 0.315 m | 6.53 N·m |
| 50 | 12.411° | 0.125 m/s | 0.317 m | 6.54 N·m |
| 100 | 12.327° | 0.123 m/s | 0.320 m | 6.56 N·m |
| 200 | 12.190° | 0.121 m/s | 0.325 m | 6.68 N·m |
| 400 | 11.994° | 0.118 m/s | 0.334 m | 7.41 N·m |

The current `100/1` pair is a moderate-effort baseline in this search. Raising `qθ` to 400 reduces peak pitch by about `0.33°` but increases peak torque by about `0.85 N·m`. With `qθ = 100`, reducing `R` to 0.25 lowers peak pitch to `11.798°` and raises peak torque to `7.48 N·m`. The sweep describes trade-offs within this range; it does not prove a globally optimal weight set. In the combined acceleration-and-push case, the current baseline reaches `12.327°`, so it does not meet a strict `12°` limit in that particular test.

### Gain schedule and validation

Each gain corresponds to a different leg height and body inertia. Interpolation avoids abrupt gain switching as the legs extend or retract. The five gain nodes were each tested in MuJoCo with a `3 N·s` push; peak pitch ranged from `2.58° to 4.52°`. These fixed-node tests do not establish stability for every possible transition between nodes.

The deployed schedule is discrete. `make_gains.py` forms the sampled matrices with a second-order Taylor approximation at `Δt = 0.002 s`, then solves the discrete algebraic Riccati equation:

```text
A_d ≈ I + AΔt + ½A²Δt²
B_d ≈ (IΔt + ½AΔt²)B
K = (R + B_dᵀPB_d)⁻¹ B_dᵀPA_d
```

The five nodes in `gains.json` are:

| COM distance `d` (m) | Pitch inertia `I_p` (kg·m²) | `K = [K_x, K_θ, K_ẋ, K_θ̇]` |
|---:|---:|---|
| 0.0893 | 0.1334 | [−0.982, −20.362, −4.746, −2.979] |
| 0.1336 | 0.1368 | [−0.983, −25.537, −4.345, −3.620] |
| 0.1779 | 0.1402 | [−0.983, −30.473, −4.166, −4.361] |
| 0.2222 | 0.1435 | [−0.984, −35.110, −4.076, −5.173] |
| 0.2665 | 0.1469 | [−0.985, −39.437, −4.027, −6.034] |

The full-model wheel-torque limit is the combined continuous limit of both wheel motors. Fixed-node push trials support the current schedule; scheduled stability during rapid leg motion still requires integrated testing.

Flat-ground tracking results for the current full-model controller are:

| Controller | Target speed | Completed | Cruise speed-error RMS | Mean absolute pitch | Peak pitch |
|---|---:|---:|---:|---:|---:|
| LQR | 5 m/s | Yes | 0.022 m/s | 0.61° | 11.28° |
| Cascaded PI–PD | 5 m/s | Yes | 0.076 m/s | 0.40° | 11.20° |
| LQR | 10 m/s | Yes | 0.022 m/s | 0.32° | 11.28° |

The 5 m/s LQR run tracks speed more closely than the PI–PD baseline in this test, while the PI–PD run has slightly lower mean absolute pitch. After braking to zero, the LQR shows slow speed drift; the final 2 s speed-error RMS was 0.355 m/s, compared with 0.190 m/s for PI–PD. A separate `10 N·s` push test remained upright with an `8.04°` peak pitch.

![Flat-ground speed tracking and pitch](results/A2_speed_tracking.png)

The often-cited 60° phase-margin property applies to continuous-time, single-input LQR with ideal full-state feedback. A2 uses a sampled controller with torque limits; the theoretical margin is not a guarantee for the full discrete, saturated robot. See [Zhang and Fu](https://www.eng.newcastle.edu.au/~mf140/home/Papers/LQR_revisit.pdf) for a discussion of how to interpret this result.

## Active leg suspension

The leg controller uses IMU orientation, angular rate, acceleration, and joint encoders. It rotates measured specific force into world coordinates, removes gravity, and filters the estimated vertical body speed with a 0.5 s time constant. The controller does not use MuJoCo’s hidden body-velocity state.

A virtual spring of `726 N/m`, damping ratio `0.7`, and gravity feedforward control the leg response. Skyhook damping uses estimated body velocity to oppose body motion. A stroke guard adds damping near the `±60 mm` suspension limit.

The estimated vertical acceleration is rotated from the IMU frame into world coordinates and gravity is removed. Vertical speed is estimated with leaky integration, `v̂_z[k] = exp(−Δt/0.5)(v̂_z[k−1] + Δt a_z[k])`, which limits long-term drift. The vertical spring and damping forces are mapped to hip torques with the transpose of the five-bar velocity Jacobian. Roll compensation uses IMU roll and roll rate to command a differential left/right leg-height target.

The software end-stop starts at 45 mm of leg-height offset, leaving 15 mm before the nominal 60 mm limit. It adds a `5,000 N/m` virtual spring and `200 N·s/m` damping against outward motion. It reduces travel but cannot guarantee that the model stays inside the hard limit during a violent transient.

### Reduced quarter-car frequency model

Suspension concepts are also compared with a separate two-degree-of-freedom quarter-car model. This is a frequency-response study, not the controller used by MuJoCo. Per side, the sprung mass is `m_s = m_p/2 = 4.604 kg` and the unsprung mass is `m_u = m_w/2 = 3.203 kg`. The virtual-leg stiffness is `k_s = 726 N/m`, selected for a body mode near 2 Hz. Tire stiffness `k_t = 19 kN/m` is a proxy inferred from about 4 mm static contact compression, not a measured tire property. Tire damping is approximated as critical damping, `c_t = 2√(k_t(m_s + m_u)) = 770 N·s/m`, to avoid an undamped ideal-tire resonance.

| Mode | Suspension damping | Model interpretation |
|---|---:|---|
| Passive | `ζ = 0.25`, `c_p = 28.9 N·s/m` | Relative spring-damper |
| Impedance | `ζ = 0.7`, `c_i = 80.9 N·s/m` | Relative damping with active spring and gravity feedforward |
| Skyhook | Equivalent `ζ = 0.7` | Damping on sprung-mass absolute velocity |

The analysis assumes uniform road-displacement power over 5–20 Hz, corresponding to roughly 0.5–2 m wavelengths at 10 m/s. It reports the normalized acceleration gain

`G_a = sqrt( ∫₅²⁰ (2πf)⁴ |Z_s/Z_r|² df / ∫₅²⁰ (2πf)⁴ df )`,

where `Z_s/Z_r` is sprung-mass displacement per unit road displacement. The result is a band-limited ratio, not a measured acceleration in m/s²:

| Mode | `G_a` | Reduction relative to locked legs |
|---|---:|---:|
| Locked legs | 0.804 | Baseline |
| Passive spring-damper | 0.0673 | 91.6% |
| Active impedance | 0.1669 | 79.2% |
| Skyhook | 0.0200 | 97.5% |

In this linear model, relative damping transmits more high-frequency road motion to the body, so the chosen impedance parameters perform worse than the lower-damped passive case. Skyhook performs best in this comparison. Without gravity feedforward, the virtual spring would sag by `m_s g/k_s ≈ 62 mm`, slightly more than the nominal travel. The model omits actuator limits, stroke saturation, pitch coupling, and nonlinear tire contact, so these frequency results do not replace full-model tests.

In the reported rough-road speed runs, skyhook reduced vertical acceleration relative to locked legs:

| Speed | Locked-leg RMS | Skyhook RMS | Reduction |
|---:|---:|---:|---:|
| 1 m/s | 3.226 m/s² | 0.329 m/s² | 89.8% |
| 3 m/s | 6.371 m/s² | 1.058 m/s² | 83.4% |
| 5 m/s | 11.256 m/s² | 1.298 m/s² | 88.5% |

![Rough-road suspension comparison](results/A2_random_road_comparison.png)

A separate matched-course comparison found that skyhook reduced vibration beyond a passive spring-damper baseline by 28%, 48%, and 52% at 1, 3, and 5 m/s, respectively. It uses more suspension travel: the 5 m/s skyhook run reached about 49 mm, within the 60 mm limit.

Across eight paired random-road seeds at 1 m/s, mean vertical-acceleration RMS was 1.939 m/s² with locked legs, 0.237 m/s² with continuous skyhook, and 0.373 m/s² with adaptive skyhook. Results varied with the road profile: only five of eight seeds achieved at least 50% improvement. In one adaptive-skyhook trial, peak roll reached 13.32°, so the adaptive mode remains experimental.

The legs also affect rollover behavior. On a separate 5 m/s rough-road run, locked-leg roll reached 25.6°, close to the estimated 26.2° static tip angle; skyhook roll was 2.2°. On a one-sided 5 cm bump, enabling roll compensation reduced peak roll from 6.30° to 5.18°.

![One-sided bump roll comparison](results/A2_single_side_roll.png)

Heading hold is a separate differential-wheel controller driven by torso IMU heading and yaw rate. On the rough-road course, it reduced lateral drift:

| Speed | With heading hold: lateral offset / peak yaw | Without heading hold: lateral offset / peak yaw |
|---:|---:|---:|
| 1 m/s | 0.10 m / 10.0° | 0.71 m / 21.5° |
| 3 m/s | 0.10 m / 5.0° | 0.32 m / 8.6° |
| 5 m/s | 0.22 m / 2.9° | 0.31 m / 3.8° |

## Model hierarchy, operating envelope, and limitations

A2 uses a hierarchy of models for different questions. The fixed-height four-state wheel-pendulum model supports LQR design and weight sweeps. The two-degree-of-freedom quarter-car model compares suspension frequency response. `feasibility.py` uses a small-signal quarter-car response, a stand-pose five-bar Jacobian, and the motors’ speed-dependent torque envelope to screen rough-road cases. Full 3D MuJoCo runs provide the nonlinear validation.

The feasibility map probes a single `40 mm` sinusoidal road over wavelengths `0.4–3.0 m` at `1, 3, 5, 7, and 10 m/s`. It repeats the calculation at tire stiffnesses of `10, 19, and 30 kN/m`, assumes pure rolling to calculate motor speed, and maps suspension force/rate through the stand-pose Jacobian. It omits pitch coupling, multi-frequency road input, impacts, wheel lift-off, and joint inertia. At 10 m/s it predicts about 50 mm of stroke, while the full model exceeds 60 mm and falls; this difference shows why the small-signal map is an operating-envelope estimate rather than a safety proof.

`linearize_full.py` uses `mujoco.mjd_transitionFD` to save a 32-state, 6-input linearization at five leg heights. Some modes remain near the unit circle because the linearization points drift slowly. Its full-state `K/P` values are diagnostic only; the deployed balance controller uses the four-state gain schedule.

![Small-signal rough-road and motor-envelope map](results/A2_feasibility.png)

- A stroke-guarded full-model run completed the rough-road course at 5 m/s with 1.378 m/s² vertical-acceleration RMS, 0.048 m/s speed-error RMS, and 48.6 mm maximum stroke. Hip torque reached 22.19 N·m briefly.
- Direct 10 m/s rough-road operation fell in about 0.514 s after exceeding 60 mm suspension travel. A conservative speed cap of 5 m/s is used before the tested rough section; this is not evidence that 10 m/s rough-road travel passed.
- An extended rough-road speed sweep completed at 6 m/s but fell at 7 m/s. The conservative 5 m/s cap retains margin for the validated operating mode.
- The idealized flat-ground speed sweep reached 17 m/s without aerodynamic or rolling resistance. Adding the project’s estimated `C_rr = 0.015` and `C_dA = 0.15 m²` places the expected flat-ground limit near 15.3 m/s; neither value is a hardware test.
- The adaptive skyhook mode is still experimental. Only five of eight tested road seeds reached 50% vibration reduction, and one seed produced a 13.32° peak roll.
- The reduced models and all reported results are simulation studies; no hardware validation is claimed.

## Reproducing A2 results

Run commands from the repository root. Follow the root README’s environment setup; the A2 scripts use NumPy, SciPy, MuJoCo, and Matplotlib. Video generation also uses ImageIO.

```powershell
python A2_Balance_and_Suspension/code/make_gains.py
python A2_Balance_and_Suspension/code/verify_schedule.py
python A2_Balance_and_Suspension/code/sweep_lqr_weights.py
python A2_Balance_and_Suspension/code/feasibility.py
python A2_Balance_and_Suspension/code/linearize_full.py
python A2_Balance_and_Suspension/code/evaluate_a2.py speed5_pid --record
python A2_Balance_and_Suspension/code/evaluate_a2.py bumps10_skyhook --rough-speed-cap 5 --stroke-guard
python A2_Balance_and_Suspension/code/random_road_report.py
```

Key entry points:

| File | Purpose |
|---|---|
| `code/controller.py` | Wheel balance interface and heading-differential control |
| `code/leg_controller.py` | IMU-based active-leg controller |
| `code/make_gains.py` | Generate the five-node discrete LQR schedule |
| `code/verify_schedule.py` | Test the five gain nodes with MuJoCo push trials |
| `code/sweep_lqr_weights.py` | Compare LQR weight trade-offs on the stand-pose model |
| `code/feasibility.py` | Build a small-signal rough-road and motor-envelope map |
| `code/linearize_full.py` | Save full-model linearization matrices for diagnostics |
| `results/` | Simulation summaries, traces, figures, and videos |
