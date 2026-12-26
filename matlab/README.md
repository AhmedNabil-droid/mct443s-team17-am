# MATLAB, Simulink & Simscape Multibody Simulation (Team 17 AMR)

Complete mathematical modeling, closed-loop Simulink simulation, and 3D Simscape Multibody digital twin for the **MCT443s Team 17 Autonomous Mobile Robot**.

## Contents
| File / Folder | Description |
|---|---|
| `amr_params.m` | Robot physical parameters (mass, inertia, wheel radius `40 mm`, track width `244 mm`, chassis geometry, controller gains) |
| `run_amr_matlab_sim.m` | End-to-end MATLAB script simulating Task 1 (Lane Following) & Task 2 (Obstacle Avoidance) and generating analysis plots |
| `build_simulink_model.m` | Programmatically builds `amr_closed_loop_sim.slx` (kinematics + Stanley controller + ToF avoidance state machine) |
| `amr_closed_loop_sim.slx` | Closed-loop Simulink control & trajectory simulation model |
| `build_simscape_model.m` | Programmatically builds `amr_simscape_robot.slx` 3D Simscape Multibody robot model |
| `amr_simscape_robot.slx` | 3D Simscape Multibody physical robot simulation |
| `amr_simscape_data.mat` | Saved Simscape simulation data |
| `urdf/amr_robot_matlab.urdf` | Robot URDF & `chassis.stl` for Simscape import |
| `cad_shell/` | 9 STEP (`.stp`) CAD body parts for the 3D chassis assembly |
| `results/` | Generated plots: `task1_analysis.png`, `task2_trajectory.png`, `task2_signals.png` |

## Quick Start (MATLAB)
```matlab
cd matlab
amr_params              % Load robot & controller parameters
run_amr_matlab_sim      % Run Task 1 & Task 2 analysis + plots
open_system('amr_closed_loop_sim')
open_system('amr_simscape_robot')
```
