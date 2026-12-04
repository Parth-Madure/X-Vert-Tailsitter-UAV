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
│   ├── BTP_Report.pdf                                               # Complete BTP thesis report (derivations, code & results)
│   └── BTP_Presentation.pdf                                         # BTP presentation slides & simulation walkthrough
├── models/
│   ├── controller_2_INDI_Robust.slx                                 # Closed-loop 6-DOF INDI + flatness + robustness model
│   └── Controller_1_model.slx                                       # Baseline 8-phase cascaded longitudinal control model
├── references/
│   ├── A_global_controller_for_flying_wing_tailsitter_vehicles.pdf  # Ritz & D'Andrea (ICRA 2017)
│   └── Modeling_and_Control_of_a_Tailsitter_UAV.pdf                 # Chiappinelli & Nahon (ICUAS 2018)
├── results/
│   ├── Simulation_videos/                                           # 3D trajectory & controller flight animations (.mp4)
│   ├── Optimised_Trajectory.png                                     # Optimised 3D climb-and-circle reference
│   ├── INDI_architecture.png                                        # 8-block INDI + flatness + mixer architecture
│   ├── Trajectory_pipeline.png                                      # Septic-spline fmincon & 14-channel export pipeline
│   ├── baseline_architecture.png                                    # 8-phase cascaded baseline architecture
│   ├── Xvert_cad.png                                                # Twin-tractor flying-wing CAD rendering
│   ├── hover_cruise_attitude.png                                    # Hover vs. cruise force & attitude schematic
│   └── Coordinate_frames.png                                        # NED/body frames & elevon sign convention
├── .gitignore
└── README.md