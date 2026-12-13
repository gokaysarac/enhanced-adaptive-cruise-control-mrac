# Enhanced Adaptive Cruise Control with MRAC

Term project for **ME579 Adaptive Control Systems**, Bilkent University (Fall 2024).

Conventional adaptive cruise control (ACC) uses PID controllers tuned for one road condition. When the tyre–road friction changes suddenly (rain, ice), the vehicle dynamics change with it and a fixed controller can no longer track the desired speed. This project models the nonlinear longitudinal dynamics of a car on an incline and uses **output-feedback Model Reference Adaptive Control (MRAC)** so that the vehicle tracks a reference model even when the road friction is unknown. A **projection operator** then keeps the adaptive parameters bounded under disturbances.

![Free body diagram](figures/free_body_diagram.png)

## What is in the project

- **Vehicle model.** Bicycle-model longitudinal dynamics on a 5° incline with Pacejka Magic Formula tyre forces (slip-dependent), load transfer between the axles, aerodynamic drag, rolling resistance and front/rear wheel rotational dynamics. States: vehicle speed and both wheel speeds; input: drive torque.
- **PID baseline.** A PID tuned for μ = 0.8 loses tracking when the plant friction drops to μ = 0.3, which motivates adaptive control.
- **Output-feedback MRAC.** The model is linearised at different friction values: poles, zeros and gain of the plant change, but the sign of the high-frequency gain is known and the relative degree is n* = 2. The general n* = 2 MRAC structure is therefore used, with the modified error signal and adaptive law from Narendra & Annaswamy. The reference model uses μ = 0.8, the plant μ = 0.3, and the reference input is 200 + 50 sin(t).
- **Tuning.** Lowering the adaptation gain from γ = 1 to γ = 0.3 removes most of the initial oscillation in the tracking error.
- **Robustness.** With a uniform random disturbance (±500) on the control input, the tracking error stays around zero but the adaptive parameters drift without bound. A projection operator (Lavretsky & Gibson) bounds them: ‖k‖, ‖θ1‖ ≤ 4.195 and ‖θ0‖, ‖θ2‖ ≤ 1.048. The trade-off is slightly more oscillation.

## Results

| PID, friction drops to μ = 0.3 | MRAC, γ = 0.3 |
|---|---|
| ![PID response](figures/pid_response_mu_change.png) | ![MRAC response](figures/mrac_gamma03.png) |

| MRAC with disturbance: parameters drift | MRAC + projection operator: parameters bounded |
|---|---|
| ![Parameters without projection](figures/mrac_disturbance_parameters.png) | ![Parameters with projection](figures/mrac_projection_parameters.png) |

All figures are in [`figures/`](figures). The derivation and discussion are in the [final report](report/final_report.pdf).

## Repository structure

```
├── models/
│   ├── plant_linearization.slx       # nonlinear plant at mu = 0.8 / 0.5 / 0.3, used for linearisation
│   ├── pid_baseline.slx              # PID tuned at mu = 0.8 acting on the mu = 0.3 plant
│   ├── mrac_output_feedback.slx      # output-feedback MRAC (n* = 2), with a uniform random disturbance block on the input
│   └── mrac_projection_operator.slx  # MRAC with projection operator in the adaptive laws
├── scripts/
│   ├── vehicle_parameters.m          # parameters, k_p, transfer functions and projection settings - run first
│   ├── run_acc.m                     # simulates the PID baseline and both MRAC models
│   └── proj.m                        # projection operator (same code as the MATLAB Function blocks)
├── figures/                          # plots and diagrams from the report
└── report/                           # proposal, progress report and final report
```

## How to run

Requires MATLAB/Simulink (models saved in R2024b, tested in R2026a).

```matlab
cd scripts
run_acc          % loads the parameters and simulates the PID baseline and both MRAC models (50 s each)
```

To work with a single model:

```matlab
cd scripts
vehicle_parameters                % vehicle, road, initial conditions, k_p, projection settings
cd ../models
open_system('mrac_output_feedback')
```

The scopes show reference-model velocity, plant velocity, tracking error e1 and the adaptive parameters θ1, k, θ0, θ2.

## Tools

MATLAB, Simulink, Simulink Control Design (Model Linearizer, PID Tuner)

## References

- K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, Dover, 2005.
- E. Lavretsky and T. Gibson, "Projection Operator in Adaptive Systems," 2011.
- H. B. Pacejka, *Tire and Vehicle Dynamics*, 2nd ed., Butterworth-Heinemann, 2005.
