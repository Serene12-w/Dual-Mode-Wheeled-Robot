# ME 139/239 V2 Dual-Mode Wheeled Robot

A University of California, Berkeley ME 139 course project on a two-wheel, five-link robot for upright driving, hanging-mode travel, and sequential stair climbing. One body-and-leg assembly supports both balance modes: the robot balances above the wheel axle while upright, rotates into a stable hanging posture, then uses its inverted body as a third support while stepping onto stairs.

![V2 robot CAD model with the lid removed](README/figures/CAD_stand_open.png)

## Team Contributions

**Team Lead:** Zhiming Xu

| Part | Team member | Responsibility |
|---|---|---|
| **A1 — Design and modeling** | **[Zhiming Xu](https://github.com/xzm320)** | Linkage sizing, kinematics and dynamics, geometry checks, shared parameters, CAD, and the common MuJoCo model. |
| **A2 — Balance and suspension** | **[Xinyue Zhang](https://github.com/Serene12-w)** | Upright balance, speed tracking, IMU-based leg control, active suspension, and straight-line control. |
| **A3 — Mode switching** | **[Ke Geng](https://github.com/Bahatiii)** | Hybrid state machine, upright/hanging transitions, hanging-mode driving, swing-up, braking, and capture. |
| **A4 — Stair climbing** | **Hengrui Zhao** | Three-point stair planner, contact-force checks, sequential wheel lifting, and stair validation. |

## Robot Architecture and Operation

### System Assembly

Each side has a five-bar linkage with two actuated body pivots. The upper links connect the body to the elbows; the lower links meet at the wheel axle, point O. Coordinated hip motion changes the axle position relative to the body, while separate wheel motors provide drive torque.

- Four hip actuators are mounted inside the body, two per side.
- Each wheel motor is mounted to a lower link. Wheel-drive reaction torque therefore loads both the link and hip actuators.
- The body lid is a load-bearing contact surface used during stair climbing.
- Dished wheel plates keep the wheel-center track at 450 mm while overlapping the linkage layer in the axial layout.

### Three Key Poses

The robot uses an upright stance for driving, a compact posture before rotating, and a hanging posture for parking, low-speed travel, and stair climbing. The linked figure shows the reference geometry and 180-degree rotation envelope.

![Three reference poses and the 180-degree rotation envelope](README/figures/F2_Key_Poses_EN.png)

| Reference posture | Wheel axle O in body frame | Joint angles qB / qC | Condition number |
|---|---:|---:|---:|
| Upright stance | (0, −281.8) mm | −135° / −45° | 1.28 |
| Compact transition | (0, −95) mm | −163° / −17° | 5.99 |
| Hanging posture | (0, −130) mm | −158.8° / −21.2° | 3.80 |

| Upright stance | Compact transition pose | Hanging posture |
|---|---|---|
| ![Upright robot CAD pose](README/figures/CAD_stand.png) | ![Compact robot CAD pose](README/figures/CAD_compact.png) | ![Hanging robot CAD pose](README/figures/CAD_hang.png) |

In the upright pose, the body center of mass is approximately 582 mm above the wheel axle. The compact pose brings the axle to about 95 mm below the body center and fits the assembly inside the wheel envelope. In hanging mode, the body is inverted and its center of mass lies below the axle, creating a pendulum-like stable posture.

### 180° Mode Transition

The wheel-driven assembly rotates the body and legs by 180 degrees around the wheel axle. The five-bar linkage stays in its compact joint configuration during the rotation, so the transition does not require crossing the linkage singularity. The modeled sweep radius is about 260 mm inside the 300 mm wheel radius.

A3 coordinates the transition with a hybrid state machine:

1. **Upright to hanging:** retract the legs to the compact pose, lower the body with a quintic trajectory, then damp the pendulum motion before entering hanging drive.
2. **Hanging to upright:** prepare the compact pose, swing up using a trajectory or energy controller, transfer to the upright LQR when the capture condition is met, brake, then extend the legs.

![A3 mode-switching state machine](A3_Mode_Switching/results/A3_state_machine.png)

### Stair-Climbing Sequence

The inverted body rests on the upper tread as a third support. One wheel remains on the lower step while the other is lifted; the planner then repeats on the opposite side. This sequential cycle lets the robot pause at intermediate poses while keeping the center of mass inside the support polygon.

The A4 sequence uses waypoints K0 → K1a → K1b → K1c → K2 → K3 → K4. The contact-force quadratic program balances gravity and moments while enforcing friction-cone and wheel-torque bounds. At the K1c body-on-tread check with friction coefficient μ = 0.6, the QP found a feasible contact distribution with wheel torque constrained to ±2 N·m.

![A4 stair-climbing keyframes](README/figures/F3_Stair_Keyframes_EN.png)

![A4 measured wheel-torque comparison for stair support strategies](A4_Stair_Climbing/results/A4_strategy_comparison.png)

Both 150 mm riser / 300 mm tread and 170 mm / 280 mm stair profiles completed the ordinary three-riser sequence. The fast-sequential schedule reduced each riser cycle from 40 s to 22.5 s. Across these runs, pitch deviation stayed below 0.85°, yaw below 3.3°, hip torque at or below 11.7 N·m, and wheel-drive torque at or below 14.8 N·m. The minimum reported center-of-mass margin on the 170/280 mm profile was about 2.3 cm.

### Integrated Mission

The integrated mission links the controllers into one stair-climbing task:

**Upright approach → retract and lower → hanging drive to K0 → climb to the landing → swing up and capture → extend and drive away.**

On the 150/300 mm profile, the complete simulation completed the five-rise climb, reached the top landing, returned to upright, and finished in 156 s. The body acts as a third support during the wheel-lift sequence; once both wheels are on the landing, A3 takes over for the return to upright.

![Integrated mission simulation contact sheet](Integration/results/mission_B_150_300_contact_sheet.png)

## Use Scenarios

- **Upright travel on flat ground:** LQR balance and speed control support acceleration, cruise, and stopping. The full-model 10 m/s flat-ground run had 0.022 m/s cruise speed-error RMS.
- **Uneven-ground travel:** the active legs provide skyhook and adaptive suspension. The reported rough-road study covers 1, 3, and 5 m/s.
- **Stable parking and low-speed travel:** hanging posture is stable without upright balance control; a hanging-drive trial averaged 1.023 m/s with 0.30° steady swing-angle error.
- **Stair ascent:** sequential three-point support lifts the wheels one at a time, with hold states between steps.
- **End-to-end demonstration:** the integrated 150/300 mm stair mission exercises A2 balance, A3 posture transitions, and A4 stair climbing in one run.

## Model Parameters

### Geometry

| Parameter | Value |
|---|---:|
| Body envelope | 380 × 300 × 120 mm |
| Hip-pivot spacing BC | 110 mm |
| Upper links BA and CD | 190 mm each |
| Lower links AO and DO | 240 mm each |
| Wheel | 600 mm diameter × 30 mm wide, solid rubber |
| Wheel-center track | 450 mm |
| Active suspension stroke | ±60 mm |
| Target flat-ground speed | 10 m/s |

The dimensions are stored in `00_Shared/Robot_Parameters_V2.json`. `00_Shared/geometry_check_v2.py` is the input and geometry-check script that generates the shared parameter file.

### Actuators

| Actuator | Quantity | Rated torque | Peak torque | No-load speed |
|---|---:|---:|---:|---:|
| AK10-9 V3.0 KV60 hip motor | 4 | 18 N·m | 53 N·m | 320 rpm |
| AK80-9 V3.0 KV100 wheel motor | 2 | 9 N·m | 22 N·m | 570 rpm |

Each motor uses a 9:1 gear ratio. At 318 rpm, the wheel-motor speed/torque envelope provides about 12.58 N·m peak torque. The wheel-motor stator is fixed to a lower link, so its reaction torque is included in hip-load analysis.

### Mass, Frames, and Reference Values

| Quantity | Reference value |
|---|---:|
| Total robot mass | 15.62 kg |
| Upright center-of-mass height | 0.457 m |
| Upright pitch inertia | 0.760 kg·m² |
| Upright single-hip static gravity torque | 6.57 N·m |
| Hanging single-hip static gravity torque | 9.40 N·m |
| Hanging small-angle pendulum frequency | 1.16 Hz, wheels free |
| Upright open-loop divergence rate | approximately 7.0 s⁻¹ |

Angles are in degrees in the shared JSON; other values use SI units. Wheel axle O is the linkage endpoint, and the body frame is used for the reference-pose coordinates.

### Simulation Model

The shared model is a full 3D closed-chain MuJoCo model with flat, bump, 150/300 mm stair, and 170/280 mm stair terrain presets. `00_Shared/model/build_mjcf.py` generates the MJCF model, `00_Shared/model/verify_model.py` compares it with analytical references, and `00_Shared/v2sim.py` is the simulation entry point. The project model verification records 40 passing checks.

CAD generation provides stand, compact, and hanging poses with 122 modeled parts. The project also includes analysis plots, controller traces, CSV experiment records, JSON summaries, and MP4 simulation videos in the task result folders.

## Controller Design and Results

### A1 — Design Analysis

A1 checks the feasible geometry region using wheel clearance during rotation, 17 cm stair reach, compact-pose reachability, and five-bar transmission quality. The selected 240 mm lower link and 300 mm wheel radius satisfy these combined design constraints.

The analytic velocity Jacobian maps hip rates to wheel-axle velocity, `J_v = H⁻¹K`; its transpose maps axle/contact force to hip torque. Numerical checks report a 3.3 × 10⁻¹⁶ m forward/inverse closure error over 2,000 random points and a maximum Jacobian finite-difference error of 3.8 × 10⁻¹⁰ m/rad. The upright, compact, and hanging condition numbers are 1.28, 5.99, and 3.80, respectively; the sampled ±60 mm suspension range is 1.00–1.86.

![A1 design-constraint map](A1_Design_and_Model/results/A1_constraint_map.png)

![A1 workspace and condition-number analysis](A1_Design_and_Model/results/A1_workspace_condition.png)

### A2 — Balance and Active Suspension

The wheel controller uses the four-state vector `s = [x, θ, ẋ, θ̇]`, with axle position x and body pitch θ. A full-state LQR computes wheel torque; five gain sets cover different leg lengths and interpolate between nodes at a 2 ms control cycle. A cascaded PI–PD controller is available as a comparison.

The leg controller uses IMU acceleration and joint encoders, removes gravity from the vertical acceleration estimate, and filters estimated body velocity with a 0.5 s time constant. Virtual spring and damping control provide impedance and skyhook behavior. The nominal spring stiffness is 726 N/m with damping ratio 0.7; the stroke guard adds damping near the ±60 mm travel boundary.

| Rough-road speed | Locked-leg vertical acceleration RMS | Skyhook RMS | Reduction |
|---:|---:|---:|---:|
| 1 m/s | 3.226 m/s² | 0.329 m/s² | 89.8% |
| 3 m/s | 6.371 m/s² | 1.058 m/s² | 83.4% |
| 5 m/s | 11.256 m/s² | 1.298 m/s² | 88.5% |

At 5 m/s, the completed rough-road run had 0.048 m/s speed-error RMS, 3.04° mean absolute pitch, and 50 mm maximum leg-height offset. Hip torque peaked at 12.51 N·m. Across eight paired road-seed runs, mean vertical acceleration RMS was 1.939 m/s² with locked legs, 0.237 m/s² with skyhook, and 0.373 m/s² with adaptive skyhook.

![A2 paired random-road suspension comparison](A2_Balance_and_Suspension/results/A2_random_road_comparison.png)

Straight-line differential control reduces lateral drift: at 1 m/s, maximum lateral offset over an 18 m rough-road run was 0.10 m with the controller and 0.71 m without it. Flat-ground runs reached 10 m/s; the model's idealized speed sweep reached 17 m/s, while the road-load estimate with drag and rolling resistance places the expected flat-ground limit near 15.3 m/s.

### A3 — Mode Switching

A3 uses quintic trajectories, local inverse dynamics, and a hybrid mode state machine. Upright-to-hanging motion retracts the legs and lowers the body. Hanging-to-upright motion uses either a quintic swing-up trajectory or energy pumping, then transfers to LQR capture, braking, and leg extension.

The handoff uses a local LQR capture condition, `eᵀPe < 0.65c`, evaluated against a moving reference during the swing-up. In the nominal full-model comparison, the energy method captured in 0.426 s with 13.77 N·m peak hip torque and 0.545 m axle travel including braking. The 1.0 s trajectory captured in 1.000 s with 17.39 N·m peak hip torque and 0.865 m travel.

| Swing-up controller | Randomized trials accepted | Maximum capture time | Maximum applied hip torque | Maximum axle travel |
|---|---:|---:|---:|---:|
| 1.0 s trajectory | 100 / 100 | 1.000 s | 18.00 N·m | 0.890 m |
| Energy method | 100 / 100 | 0.438 s | 15.03 N·m | 0.564 m |

The 100 trials for each method varied friction from 0.4 to 0.9, scaled mass and inertia by ±10%, and perturbed the initial angle and angular rate. The complete upright–hanging–upright cycle returns to the upright state and completes extension in about 15 s.

![A3 swing-up method comparison](A3_Mode_Switching/results/A3_strategy_comparison.png)

### A4 — Stair Climbing

At each key pose, the stair planner checks center-of-mass support and solves for contact forces subject to force/moment equilibrium, friction-cone limits, and wheel-torque bounds. The body-on-tread support reduces the drive demand during the critical transfer: the measured total wheel-torque peak is approximately 29–30 N·m for unsupported body transfer and approximately 12 N·m with the body supported on the tread.

The 150/300 mm and 170/280 mm profiles both completed three-riser validation. The measured maximum wheel-drive torque was 14.63–14.75 N·m in the representative three-rise runs; hip torque stayed below 11.7 N·m in the fast-sequential runs. The 170/280 mm run retained about 2.3 cm minimum center-of-mass margin during the wheel lift.

![A4 170/280 mm stair simulation at a hold pose](A4_Stair_Climbing/results/A4_validated_170_280_final.png)

## Full-System Torque Review

Actuator traces are collected from the full MuJoCo model. Values below are peak / RMS torque from representative runs.

| Scenario | Hip torque peak / RMS | Wheel torque peak / RMS |
|---|---:|---:|
| Flat acceleration to 10 m/s | 8.79 / 7.00 N·m | 2.89 / 1.41 N·m |
| Rough road at 5 m/s with skyhook | 12.51 / 7.12 N·m | 2.48 / 1.21 N·m |
| 1 s swing-up and capture | 17.39 / 8.65 N·m | 5.45 / 1.50 N·m |
| Three 170/280 mm stair rises | 9.83 / 6.47 N·m | 14.63 / 5.34 N·m |

RMS values are compared with actuator rated torque; instantaneous peaks are compared with peak torque and the wheel motor's speed-dependent torque envelope.

## Reproduction

The documented Windows setup uses Python 3.12, MuJoCo 4.0.1, NumPy, SciPy, Matplotlib, CadQuery, OSQP, and imageio/imageio-ffmpeg for video output.

```powershell
.\setup\install_env_windows.bat
```

From the repository root, representative commands are:

```powershell
python 00_Shared/v2sim.py --terrain bumps --pose stand
python 00_Shared/model/build_mjcf.py
python 00_Shared/model/verify_model.py
python A1_Design_and_Model/code/a1_analysis.py
python A2_Balance_and_Suspension/code/evaluate_a2.py bumps10_skyhook --rough-speed-cap 5 --stroke-guard
python A3_Mode_Switching/code/experiments.py --suite demos --video
python A4_Stair_Climbing/code/validate_stairs.py
.\Integration\run_mission.bat
```

The complete mission video and raw experiment evidence are available here:

- [A3 upright–hanging–upright cycle](A3_Mode_Switching/results/A3_cycle.mp4)
- [A4 170/280 mm stair run](A4_Stair_Climbing/results/A4_validated_170_280.mp4)
- [Integrated 150/300 mm mission](Integration/results/mission_B_stairs_150_300.mp4)
- [Integration results and trajectory records](Integration/results/)

## Repository Layout

```text
00_Shared/                    Shared parameters, CAD, and 3D MuJoCo model
A1_Design_and_Model/          Mechanism analysis and design constraints
A2_Balance_and_Suspension/    Balance, speed, suspension, and road studies
A3_Mode_Switching/            Hybrid mode controller and swing-up studies
A4_Stair_Climbing/            Stair planner, contact checks, and validation
Integration/                  Combined mission, run scripts, and results
README/figures/               Shared project figures and CAD renders
setup/                        Windows environment and model-check scripts
```

## License

This project is distributed under the [Apache License 2.0](LICENSE).
