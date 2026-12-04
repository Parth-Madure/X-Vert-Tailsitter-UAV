# X-Vert Tailsitter VTOL UAV — 6-DOF Modeling & Nonlinear Flight Control

Nonlinear 6-DOF flight dynamics modeling, trajectory tracking, and full-envelope flight control simulation for the **E-flite X-Vert VTOL** flying-wing tailsitter UAV in MATLAB/Simulink.

## Repository Structure

```text
X-Vert-Tailsitter-UAV/
├── docs/
│   └── BTP_Presentation.pdf                                         # Architecture, derivations & simulation slides
├── models/
│   ├── Tailsitter_sim_2_test_cl.mdl                                 # Closed-loop 6-DOF tailsitter simulation model
│   └── tailsitter_TA_1.mdl                                          # Baseline tailsitter dynamics & trim/attitude model
├── references/
│   ├── A_global_controller_for_flying_wing_tailsitter_vehicles.pdf  # Global INDI + differential flatness reference
│   └── Modeling_and_Control_of_a_Tailsitter_UAV.pdf                 # Aerodynamic & 6-DOF tailsitter modeling reference
├── results/                                                         # Trajectory & attitude transition plots
├── .gitignore
└── README.md