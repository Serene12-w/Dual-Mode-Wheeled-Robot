# ME239 V2 Dual-Mode Wheeled Robot

A ME239 course project on the design and MuJoCo simulation of a two-wheel, five-link robot. The robot can drive in an actively balanced upright mode, rotate its body and legs around the wheel axle, and settle into a passively stable hanging mode. In stair-climbing mode, the inverted body rests on a stair tread as a third support while the legs lift the wheels one at a time.

![V2 robot CAD model with the lid removed](README/figures/CAD_stand_open.png)

## Project overview

- **Upright driving:** The body is above the wheel axle. Feedback control keeps the robot balanced, while the legs act as active suspension.
- **Hanging mode:** The body is below the wheel axle, creating a stable posture for parking, low-speed travel, and stair climbing.
- **Mode transition:** The wheel-driven assembly rotates the body and legs by 180 degrees around the axle to move between the two modes.
- **Stair climbing:** The body contacts the upper tread as a third support. The robot lifts each wheel in sequence and can pause between steps.

The repository combines a shared robot-parameter file, CAD and geometry tools, a closed-chain MuJoCo model, task-specific controllers, and simulation results.

## Team contributions

| Part | Team member | Responsibility |
|---|---|---|
| **A1 — Design and modeling** | **Zhiming Xu** | Mechanical design rationale, kinematic and dynamic analysis, shared parameters, CAD, and the common MuJoCo model. |
| **A2 — Balance and suspension** | **Xinyue Zhang** | Upright balance and speed control, plus active suspension for reducing body vibration on uneven ground. |
| **A3 — Mode switching** | **Ke Geng** | Transitions between upright and hanging modes, hanging-mode driving, and swing-up and catch control. |
| **A4 — Stair climbing** | **Hengrui Zhao** | Three-point stair-climbing sequence, contact-force feasibility checks, and simulation validation. |

## Design and simulation results

### A1 — Design constraints

The selected linkage and wheel dimensions satisfy the project's packaging, ground-clearance, workspace, and suspension-stroke constraints.

![A1 design constraint map](A1_Design_and_Model/results/A1_constraint_map.png)

### A2 — Active suspension

Road-profile simulations compare locked-leg, skyhook, and adaptive suspension behavior across multiple road seeds.

![A2 random-road suspension comparison](A2_Balance_and_Suspension/results/A2_random_road_comparison.png)

### A3 — Mode-switching controller

The controller uses a sequence of operating modes to retract the legs, lower into hanging mode, drive, swing up, catch, and extend.

![A3 mode-switching state machine](A3_Mode_Switching/results/A3_state_machine.png)

### A4 — Stair climbing

Recorded MuJoCo results include sequential stair ascent and hold states. The example below shows the robot holding on the third level for the 170 mm riser / 280 mm tread case.

![A4 stair-climbing simulation at level 3](A4_Stair_Climbing/results/A4_validated_170_280_final.png)

## Repository layout

```text
00_Shared/                    Shared parameters, CAD, and MuJoCo model
A1_Design_and_Model/          Design analysis and model work
A2_Balance_and_Suspension/    Balance, speed, and suspension control
A3_Mode_Switching/            Mode-transition and hanging-drive control
A4_Stair_Climbing/            Stair planner and contact checks
Integration/                  Combined mission scripts and results
README/figures/               Project diagrams and CAD renders
setup/                        Environment and model setup scripts
```

Each task folder contains its own README with implementation notes, scripts, and results.

## Setup and quick start

**Environment:** Python 3.12, NumPy, SciPy, Matplotlib, MuJoCo 4.0.1, and imageio. CadQuery is used for CAD generation.

On Windows, run `setup/install_env_windows.bat` to create the project environment. From the repository root, the shared model can be opened with:

```bash
python 00_Shared/v2sim.py --terrain bumps --pose stand
```

Additional Windows scripts for CAD generation and MuJoCo model verification are in `setup/`. See the task READMEs for assignment-specific commands and dependencies.

## License

This project is distributed under the [Apache License 2.0](LICENSE).
