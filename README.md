# X-Vert Tailsitter VTOL UAV — Modelling, Longitudinal Flight Control & Trajectory Optimisation

Nonlinear 6-DOF flight dynamics modeling, Incremental Nonlinear Dynamic Inversion (INDI) flight control, and differential-flatness trajectory optimization for a flying-wing tailsitter VTOL UAV in MATLAB/Simulink.

![Optimised Climb-and-Circle Trajectory](results/Optimised_Trajectory.png)

## Vehicle & Flight Envelope Overview

Tailsitter VTOL UAVs execute a **~90° pitch transition** between vertical tail-down hover ($\theta = 90^\circ$) and horizontal wing-borne cruise ($\theta \approx 0^\circ$), operating across post-stall angles of attack and strong propeller-slipstream coupling over the elevons.

| Airframe Concept | Hover vs. Level Flight Attitude |
| :---: | :---: |
| ![X-Vert CAD](results/Xvert_cad.png) | ![Hover and Cruise Attitudes](results/hover_cruise_attitude.png) |

## Control & Trajectory Architecture

### 1. Incremental Nonlinear Dynamic Inversion (INDI) Controller (`controller_2_INDI_Robust.slx`)
* **Dual-Loop Incremental Inversion:** Applies INDI to both translational acceleration and angular acceleration at **2 kHz (`0.5 ms` fixed-step `ode4`)**, canceling unmodeled aerodynamic forces implicitly via filtered IMU increments without integral windup.
* **Thrust- & Airspeed-Dependent Control Effectiveness:** Evaluates elevon pitch/roll authority online as an affine function of dynamic pressure ($V^2$) and propeller slipstream thrust ($T$) with actuator rate/saturation awareness.

![INDI Control Architecture](results/INDI_architecture.png)

### 2. Differential Flatness & Septic-Spline Trajectory Toolchain
* **Minimum-Snap / Septic Polynomials:** Optimizes segment timing (`fmincon`, $M=14$ segments) over a **175.3 m** climb-and-circle teardrop mission with $\mathcal{C}^3$ continuity and soft penalties enforcing thrust limits ($< 12\text{ N}$), elevon limits ($\pm 30^\circ$), and vertical-force singularity avoidance ($\vert{}m(a_z - g)\vert{} > 2\text{ N}$).
* **14-Channel Reference Bus:** Exports $[p, v, a, j, \psi, \dot{\psi}]$ at **100 Hz** with automated feasibility gate verification.

![Trajectory Optimisation Pipeline](results/Trajectory_pipeline.png)

## Key Simulation Results

* **Closed-Loop Climb-and-Circle Tracking (INDI, `0.70 kg` model):** Achieves **0.885 m** 3-D position RMSE across a **77.86 s** full-envelope mission.
* **Controller-Model Sensitivity (`+30%` perturbation on $\hat{k}_T$, $c_{L_T\delta}$, $I_{yy}$):** Maintains **85.4%** path efficiency (vs. **92.3%** nominal) on a 30 m Lissajous trajectory with bounded tracking error.
* **Reference Feasibility Audit:** Reduces mission duration from **91.8 s** to **79.7 s** with **0** vertical-force singularity crossings ($\min \vert{}f_{c,z}\vert{} = 5.50\text{ N}$) and **8.83 N** peak thrust demand.
* **Baseline Cascaded Controller (`Controller_1_model.slx`, `0.21 kg` model):** Formulated and linearized across hover, transition, and cruise equilibria (`results/baseline_architecture.png`).

## Simulation Videos

3D flight animations and closed-loop tracking demonstrations are stored in [`results/Simulation_videos/`](results/Simulation_videos/):

| Simulation Run | Description | Video File |
| :--- | :--- | :--- |
| **INDI — Smooth Circular Trajectory** | 3D climb-and-circle reference tracking with the 0.70 kg INDI controller | [`smooth_circular.mp4`](results/Simulation_videos/smooth_circular.mp4) |
| **INDI — Lemniscate (Figure-8) Trajectory** | Full-envelope figure-eight tracking under yaw-aligned velocity heading | [`lamniscate trajectory.mp4`](results/Simulation_videos/lamniscate%20trajectory.mp4) |
| **INDI — Smooth Infinity Trajectory** | Continuous-curvature infinity-loop flight demonstration | [`smooth_inf_traject.mp4`](results/Simulation_videos/smooth_inf_traject.mp4) |
| **INDI — Extra-Smooth Infinity Trajectory** | High-order smoothed infinity-loop trajectory tracking | [`extra_smooth_inf _trajectory.mp4`](results/Simulation_videos/extra_smooth_inf%20_trajectory.mp4) |
| **INDI — Knife-Edge Maneuver** | High-bank / aggressive attitude transition demonstration | [`smooth_knife_edge.mp4`](results/Simulation_videos/smooth_knife_edge.mp4) |
| **Baseline Controller — Profile Tracking** | 8-phase cascaded longitudinal controller hover-to-cruise profile tracking | [`Controller_1_trajectory_tracking.mp4`](results/Simulation_videos/Controller_1_trajectory_tracking.mp4) |

## Repository Structure

```text
X-Vert-Tailsitter-UAV/
├── docs/
├── models/
│   ├── Controller_1_model.slx
│   └── controller_2_INDI_Robust.slx       <-- update with fixed Simulink_INDI_model.slx
├── references/
├── results/
│   ├── Simulation_videos/
│   │   └── Controller_2_INDI/             <-- Circle, Lemniscate, and Line MP4 videos
│   └── trajectory_optimization/
│       ├── circle/                        <-- 3D & diagnostics PNGs
│       ├── lemniscate/                    <-- fixes "Lemnisacte" folder typo
│       └── line/                          <-- 3D & diagnostics PNGs
├── src/
│   └── trajectory_optimization/
│       ├── step1_params.m
│       ├── step2_flatness.m
│       ├── step3_waypoints.m
│       ├── step4_cost_weights.m
│       ├── step5_minco_optimize.m
│       ├── step6_plot_and_export.m
│       └── run_simulink_tracking.m
├── .gitignore
└── README.md

## Trajectory Optimization (MINCO + Differential Flatness)

A modular 6-step offline trajectory generation pipeline in `src/trajectory_optimization/` generates dynamically feasible, minimum-snap (MINCO) 3D trajectories with smooth VTOL takeoff, curved transition, cruise (~5 m/s), backtransition, and landing phases:

| Script | Role |
| :--- | :--- |
| `step1_params.m` | Vehicle inertia, analytic airfoil aerodynamics, physical limits, and solver settings |
| `step2_flatness.m` | Differential-flatness transform mapping `(p, v, a, j)` to `(R, q, a_T, omega)` |
| `step3_waypoints.m` | 5-phase VTOL waypoint generator (`circle`, `lemniscate`, `line`) |
| `step4_cost_weights.m` | Control effort, phase-weighted flight time, and soft constraint penalties |
| `step5_minco_optimize.m` | Minimum-snap MINCO spline solver, SQP time allocation, and 11-point feasibility audit |
| `step6_plot_and_export.m` | Diagnostics plotting and `14x1` `ref_14_ts` timeseries export for Simulink |
| `run_simulink_tracking.m` | Runs `controller_2_INDI_Robust.slx` and records 3D animated attitude tracking videos |

### Running the Pipeline
```matlab
cd src/trajectory_optimization
RP = step5_minco_optimize('circle');        % options: 'circle' | 'lemniscate' | 'line'
R  = run_simulink_tracking('circle');       % simulates INDI model and exports MP4