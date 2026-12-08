# Satellite Attitude Dynamics and Control
This project implements and simulates a satellite attitude dynamics and control system using MATLAB/Simulink

## Objectives:
Design a four-wheel (pyramidal) reaction-wheel-based attitude control system to achieve a specified target attitude within a specified time duration, within specified angular error and rate error limits.

## Key factors to account for:
1. Spacecraft rotational dynamics with external disturbance torque
2. Fault-tolerant control following a single reaction-wheel failure
3. First-order lag in wheel motor response
4. Discrete controllers operating through a zero-order hold
5. Reaction wheel torque saturation and speed limit protection
6. Zero-speed crossing avoidance for reaction wheels

## Running the simulation:
Run the [run_sim.m](matlab_simulink_dev/run_sim.m) script in MATLAB to execute all simulation scenarios for both PD and LQR controllers:
1. Nominal Operation:
    - Case A:
        - four reaction-wheel configuration + PD/LQR controller
2. Wheel Failure Scenarios:
    - Case B:
        - Single wheel failure before slew begins
    - Case C:
        - Single wheel failure mid-slew

## File Description:
- [init_sim.m](matlab_simulink_dev/init_sim.m): Initialization script that sets simulation parameters, variables, initial conditions etc
- [run_sim.m](matlab_simulink_dev/run_sim.m): Runner script for executing end-to-end nominal and wheel failure scenario simulations automatically
- [sim_model.slx](matlab_simulink_dev/sim_model.slx): Simulink model of the satellite attitude dynamics and control system
- [gain_phase_margins.m](matlab_simulink_dev/gain_phase_margins.m): Script for computing gain and phase margins of the PD controller using a simplified linear model
- [lqr_stability.m](matlab_simulink_dev/lqr_controller.m): Script to verify closed-loop stability of the discrete LQR controller by checking that all closed-loop poles lie inside a unit circle
- [sim_results/](matlab_simulink_dev/sim_results/): Output directory for simulation plots, performance metrics, and saved simulation outputs
