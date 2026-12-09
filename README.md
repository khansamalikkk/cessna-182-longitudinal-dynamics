# Cessna 182 Longitudinal Dynamics

MATLAB/Simulink models for nonlinear longitudinal motion, trim, linearization, and elevator-doublet response of a Cessna 182-class aircraft.

## What is included

- `matlab/eom.m` — nonlinear 3-DOF equations of motion with angle-of-attack-rate coupling.
- `matlab/c182_params.m` — aircraft, aerodynamic, propulsion, and flight-condition parameters.
- `matlab/trim_c182.m` — steady, level-flight trim across a range of airspeeds.
- `matlab/run_sim.m` — 300-second elevator-doublet simulation.
- `matlab/run_doublet_60.m` — diagnostic doublet response at 60 m/s and 5,000 ft.
- `matlab/linearize_c182.m` — numerical state-space linearization around a trim point.
- `matlab/animate.m` — simple 2-D trajectory animation.
- `simulink/` — selected Simulink models retained from the internship work.
- `results/cessna182_3dof_demo.mp4` — recorded demonstration of the model.

## Run it

1. Open MATLAB and set the working directory to `matlab/`.
2. Run `trim_c182` to inspect trim solutions.
3. Run `run_sim` to integrate the nonlinear model and save `sim_output.mat`.
4. Run `animate` to replay the resulting trajectory.

The scripts require MATLAB. The Simulink files additionally require Simulink. Generated `.mat`, `.fig`, `.slxc`, and `slprj/` files are ignored by Git.

## Model notes

The model uses literature/assignment-style parameters and simplified atmosphere and propulsion assumptions. It is suitable as a controls and flight-dynamics study model, not as a flight-certified or high-fidelity aircraft model.
