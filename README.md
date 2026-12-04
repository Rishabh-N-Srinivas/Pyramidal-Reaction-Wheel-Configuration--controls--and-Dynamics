# Reaction Wheel Dynamics and Controls

A MATLAB and Simulink project exploring reaction wheel motor control and spacecraft attitude dynamics. The project starts with motor characterization and wheel-speed controller tuning, then connects a four-wheel reaction wheel configuration to a spacecraft attitude simulation.

The goal is to understand how individual wheel controllers affect the motion and electrical performance of a spacecraft during commanded maneuvers. This repository includes the models, tuning scripts, and saved simulation results used throughout that process.

## Project overview

The project has two main parts:

1. **Motor modeling and control:** Characterize the reaction wheel motor and explore PID, linear quadratic regulator (LQR), and linear quadratic integral (LQI) wheel-speed controllers.
2. **Spacecraft attitude simulation:** Use four modeled wheels in a pyramid configuration to investigate spacecraft attitude maneuvers and compare wheel controllers within the larger system.

At the spacecraft level, an outer-loop attitude controller produces a desired body torque, which is allocated across the reaction wheels. The wheel controllers command the motors, and the wheel motion is coupled to the spacecraft's rotational dynamics. The model uses quaternions to describe attitude.

## Repository contents

| File or folder | Description |
| --- | --- |
| `Motor.m` | Motor class containing the motor parameters and models. |
| `motor_setup.m` | Defines the motor configurations used by the project. |
| `Motor_Characterization.m` | Motor response, frequency-response, and energy analysis. |
| `Motor Tuning/PID tuning/` | PID tuning model, tuning and metrics scripts, and saved comparison/history data. |
| `Motor Tuning/LQR tuning/` | LQR tuning model, setup and search scripts, saved gains, and tuning results. |
| `Motor Tuning/LQI tuning/` | LQI tuning model, setup and search scripts, saved gains, and tuning results. |
| `Satellite_Attitude/attitude_setup.m` | Spacecraft, wheel, controller, scenario, and simulation configuration. |
| `Satellite_Attitude/attitude_dynamics.m` | Coupled spacecraft and wheel dynamics. |
| `Satellite_Attitude/satellite_attitude.slx` | Simulink spacecraft attitude model. |
| `Satellite_Attitude/test_attitude.m` | Detailed spacecraft test and comparison script. |
| `Satellite_Attitude/test_attitude_simple.m` | Simplified spacecraft test script. |
| `Satellite_Attitude/tune_outer_pd.m` | Outer-loop PD tuning script. |
| `Satellite_Attitude/visualize_attitude_orbit.m` | Spacecraft attitude/orbit visualization script. |
| `Satellite_Attitude/Results/` | Timestamped simulation results, figures, metrics, and traces. |

## Motor control and tuning

The motor model connects electrical input to wheel speed and current. The motor tuning folders contain separate Simulink models and scripts for PID, LQR, and LQI control. Saved outputs include controller gains, tuning histories, and result workbooks where available.

The tuning scripts compare candidate designs using response and electrical metrics. These results depend on the selected motor, reference command, controller settings, scoring weights, and simulation assumptions. A selected candidate is the best according to the particular search and scoring criteria used; it is not necessarily a global optimum or the best choice for every maneuver.

## Spacecraft attitude simulation

The spacecraft model brings the four wheel models together with rigid-body dynamics and a shared attitude controller. The comparison scripts can evaluate a wheel-speed step and attitude maneuvers while recording quantities such as:

- Wheel speed and tracking error
- Spacecraft attitude and body rate
- Motor current and applied voltage
- Motor-terminal power and energy
- Attitude response and settling metrics

The detailed test script also includes physics checks and a MATLAB reference implementation. Reference-engine output is identified separately from Simulink output in the results folders.

## Results

The `Satellite_Attitude/Results/` folder contains timestamped runs. For example, `20261203_142057_643_simulink` contains PID, LQR, and LQI outputs for wheel-step and attitude cases. Individual runs in other folders contain different subsets of controllers and cases; check each run's saved configuration and traces before making a direct comparison.

| Output | Description |
| --- | --- |
| `WheelStep_comparison.png` | Wheel-step comparison plot. |
| `Attitude1_comparison.png`, `Attitude2_comparison.png`, `Attitude3_comparison.png` | Plots for the attitude maneuver cases. |
| `energy_vs_settling.png` | Energy and settling-time plot for the recorded cases. |
| `wheel_step_metrics.csv` | Summary metrics for wheel-step runs. |
| `attitude_metrics.csv` | Spacecraft attitude metrics. |
| `motor_maneuver_metrics.csv` | Per-wheel motor metrics during attitude maneuvers. |
| `comparison.xlsx` | Results tables collected in a workbook. |
| `*_trace.csv` | Time histories for individual cases and controllers. |
| `all_results.mat` | MATLAB results and associated configuration. |
| `*_motors.png` | Per-wheel motor plots for the indicated run. |

### Example results

The plots below are from the saved three-controller Simulink run. See the accompanying metrics and saved configuration for the precise conditions and interpretation.

**Wheel-speed step response**

![Wheel-step controller comparison](Satellite_Attitude/Results/20261203_142057_643_simulink/WheelStep_comparison.png)

**Attitude maneuver comparison**

![Attitude maneuver comparison](Satellite_Attitude/Results/20261203_142057_643_simulink/Attitude1_comparison.png)

**Energy and settling**

![Energy versus settling time](Satellite_Attitude/Results/20261203_142057_643_simulink/energy_vs_settling.png)

These are simulation results. Comparisons should be interpreted with the corresponding maneuver, gain source, solver settings, and model assumptions in mind. The motor-terminal energy metric does not include motor-driver losses.

## Requirements

- MATLAB
- Simulink
- Control System Toolbox

The Simulink model supplied for the spacecraft portion was saved with MATLAB R2026b Update 1. Compatibility with other releases has not been confirmed. The visualization may have additional requirements; check the comments and dependencies in `visualize_attitude_orbit.m` for the version being used.

## Getting started

1. Download or clone the repository, preserving the folder structure.
2. In MATLAB, set the repository's root folder as the current folder. Add it and the spacecraft folder to the MATLAB path:

   ```matlab
   addpath(pwd)
   addpath(fullfile(pwd, 'Satellite_Attitude'))
   ```

3. To explore the motor model and characterization, inspect `motor_setup.m` and run:

   ```matlab
   Motor_Characterization
   ```

4. To run the spacecraft model's physics self-checks, use:

   ```matlab
   checks = test_attitude('selftest');
   ```

5. To run the detailed Simulink comparison, use:

   ```matlab
   results = test_attitude('simulink');
   ```

   The default suite in the documented test script includes a wheel-speed step and separate attitude maneuvers. Depending on the settings, the run may take time and create a new timestamped results folder. For the simpler Simulink test, use `test_attitude_simple`.

6. To run the MATLAB reference implementation independently of the Simulink simulation, use:

   ```matlab
   reference_results = test_attitude('reference');
   ```

   The reference implementation provides a separate numerical comparison; it is not, by itself, validation of the Simulink model.

For the motor tuning, outer-loop tuning, and visualization workflows, open the corresponding scripts and review their setup sections before running them. Check that the intended motor, model, initial conditions, input data, and output locations are selected. Some tuning scripts create or overwrite saved gain files.

## Controller gains and configuration

The attitude setup contains editable controller gains and options for loading saved motor-controller designs. Saved gain files in the tuning folders are not necessarily applied automatically. Before comparing runs, check `attitude_setup.m` for the selected controller, gain source and load flags; verify that any saved design matches the selected motor and voltage. Review each run's stored configuration to understand which settings produced it.

## Current scope and limitations

This is a developing simulation and learning project. Results depend on the motor parameters, spacecraft inertia, wheel-axis geometry, controller gains, solver settings, and test conditions used. Confirm geometry and inertia assumptions against their original sources before drawing design conclusions.

The current models and results should not be interpreted as hardware or flight validation. The spacecraft test configuration described in `attitude_setup.m` uses zero external disturbance torque by default; additional effects and operating conditions can be added in future work.

## Future work

- Document and compare representative motor and spacecraft results under consistent test conditions.
- Refine outer-loop attitude tuning and assess the resulting control tradeoffs.
- Expand the attitude visualization and use it to communicate simulated maneuvers.
- Explore additional disturbances, sensor effects, and actuator constraints.
- Compare simulations with hardware measurements when available.
