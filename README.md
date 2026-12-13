# Reaction Wheel Dynamics and Controls

A MATLAB and Simulink project exploring reaction wheel motor control and spacecraft attitude dynamics. The project starts with motor characterization and wheel-speed controller tuning, then connects a four-wheel reaction wheel configuration to a spacecraft attitude simulation.

The goal is to understand how individual wheel controllers affect the motion and electrical performance of a spacecraft during commanded maneuvers. This repository includes the models, tuning scripts, and saved simulation results used throughout that process.

## Project overview

The project has two main parts:

1. **Motor modeling and control:** Characterize the reaction wheel motor and explore PID, linear quadratic regulator (LQR), and linear quadratic integral (LQI) wheel-speed controllers.
2. **Spacecraft attitude simulation:** Use four modeled wheels in a pyramid configuration to investigate spacecraft attitude maneuvers and compare wheel controllers within the larger system.

At the spacecraft level, an outer-loop attitude controller produces a desired body torque, which is allocated across the reaction wheels. The wheel controllers command the motors, and the wheel motion is coupled to the spacecraft's rotational dynamics. The model uses quaternions to describe attitude.

## Repository contents

|File or folder|Description|
|-|-|
|`Motor.m`|Motor class containing the motor parameters and models.|
|`motor\_setup.m`|Defines the motor configurations used by the project.|
|`Motor\_Characterization.m`|Motor response, frequency-response, and energy analysis.|
|`Motor Tuning/PID tuning/`|PID tuning model, tuning and metrics scripts, and saved comparison/history data.|
|`Motor Tuning/LQR tuning/`|LQR tuning model, setup and search scripts, saved gains, and tuning results.|
|`Motor Tuning/LQI tuning/`|LQI tuning model, setup and search scripts, saved gains, and tuning results.|
|`Satellite\_Attitude/attitude\_setup.m`|Spacecraft, wheel, controller, scenario, and simulation configuration.|
|`Satellite\_Attitude/attitude\_dynamics.m`|Coupled spacecraft and wheel dynamics.|
|`Satellite\_Attitude/satellite\_attitude.slx`|Simulink spacecraft attitude model.|
|`Satellite\_Attitude/test\_attitude.m`|Detailed spacecraft test and comparison script.|
|`Satellite\_Attitude/test\_attitude\_simple.m`|Simplified spacecraft test script.|
|`Satellite\_Attitude/tune\_outer\_pd.m`|Outer-loop PD tuning script.|
|`Satellite\_Attitude/visualize\_attitude\_orbit.m`|Spacecraft attitude/orbit visualization script.|
|`Satellite\_Attitude/Results/`|Timestamped simulation results, figures, metrics, and traces.|

## Motor control and tuning

The motor model connects electrical input to wheel speed and current. The motor tuning folders contain separate Simulink models and scripts for PID, LQR, and LQI control. Saved outputs include controller gains, tuning histories, and result workbooks where available.

The tuning scripts compare candidate designs using response and electrical metrics. These results depend on the selected motor, reference command, controller settings, scoring weights, and simulation assumptions. A selected candidate is the best according to the particular search and scoring criteria used; it is not necessarily a global optimum or the best choice for every maneuver.

## Spacecraft attitude simulation

The spacecraft model brings the four wheel models together with rigid-body dynamics and a shared attitude controller. The comparison scripts can evaluate a wheel-speed step and attitude maneuvers while recording quantities such as:

* Wheel speed and tracking error
* Spacecraft attitude and body rate
* Motor current and applied voltage
* Motor-terminal power and energy
* Attitude response and settling metrics

The detailed test script also includes physics checks and a MATLAB reference implementation. Reference-engine output is identified separately from Simulink output in the results folders.

## Results

The `Satellite\_Attitude/Results/` folder contains timestamped runs. For example, `20261203\_142057\_643\_simulink` contains PID, LQR, and LQI outputs for wheel-step and attitude cases. Individual runs in other folders contain different subsets of controllers and cases; check each run's saved configuration and traces before making a direct comparison.

|Output|Description|
|-|-|
|`WheelStep\_comparison.png`|Wheel-step comparison plot.|
|`Attitude1\_comparison.png`, `Attitude2\_comparison.png`, `Attitude3\_comparison.png`|Plots for the attitude maneuver cases.|
|`energy\_vs\_settling.png`|Energy and settling-time plot for the recorded cases.|
|`wheel\_step\_metrics.csv`|Summary metrics for wheel-step runs.|
|`attitude\_metrics.csv`|Spacecraft attitude metrics.|
|`motor\_maneuver\_metrics.csv`|Per-wheel motor metrics during attitude maneuvers.|
|`comparison.xlsx`|Results tables collected in a workbook.|
|`\*\_trace.csv`|Time histories for individual cases and controllers.|
|`all\_results.mat`|MATLAB results and associated configuration.|
|`\*\_motors.png`|Per-wheel motor plots for the indicated run.|

### Example results

The plots below are from the saved three-controller Simulink run. See the accompanying metrics and saved configuration for the precise conditions and interpretation.

**Wheel-speed step response**

!\[Wheel-step controller comparison](Satellite\_Attitude/Results/20261203\_142057\_643\_simulink/WheelStep\_comparison.png)

**Attitude maneuver comparison**

!\[Attitude maneuver comparison](Satellite\_Attitude/Results/20261203\_142057\_643\_simulink/Attitude1\_comparison.png)

**Energy and settling**

!\[Energy versus settling time](Satellite\_Attitude/Results/20261203\_142057\_643\_simulink/energy\_vs\_settling.png)

These are simulation results. Comparisons should be interpreted with the corresponding maneuver, gain source, solver settings, and model assumptions in mind. The motor-terminal energy metric does not include motor-driver losses.

## Requirements

* MATLAB
* Simulink
* Control System Toolbox

The Simulink model supplied for the spacecraft portion was saved with MATLAB R2026b Update 1. Compatibility with other releases has not been confirmed. The visualization may have additional requirements; check the comments and dependencies in `visualize\_attitude\_orbit.m` for the version being used.

## Getting started

1. Download or clone the repository, preserving the folder structure.
2. In MATLAB, set the repository's root folder as the current folder. Add it and the spacecraft folder to the MATLAB path:

```matlab
   addpath(pwd)
   addpath(fullfile(pwd, 'Satellite\_Attitude'))
   ```

3. To explore the motor model and characterization, inspect `motor\_setup.m` and run:

```matlab
   Motor\_Characterization
   ```

4. To run the spacecraft model's physics self-checks, use:

```matlab
   checks = test\_attitude('selftest');
   ```

5. To run the detailed Simulink comparison, use:

```matlab
   results = test\_attitude('simulink');
   ```

   The default suite in the documented test script includes a wheel-speed step and separate attitude maneuvers. Depending on the settings, the run may take time and create a new timestamped results folder. For the simpler Simulink test, use `test\_attitude\_simple`.

6. To run the MATLAB reference implementation independently of the Simulink simulation, use:

```matlab
   reference\_results = test\_attitude('reference');
   ```

   The reference implementation provides a separate numerical comparison; it is not, by itself, validation of the Simulink model.

For the motor tuning, outer-loop tuning, and visualization workflows, open the corresponding scripts and review their setup sections before running them. Check that the intended motor, model, initial conditions, input data, and output locations are selected. The tuning scripts print the MATLAB commands for exporting their workbooks.

## Controller gains and configuration

`Satellite_Attitude/reaction_wheel_gains.m` stores the Energy, Balanced, and Fast wheel-speed designs from the PID, LQR, and LQI tuning workbooks. The spacecraft defaults to the 6 V motor and the Balanced profile. From the project root, use:

```matlab
addpath(fullfile(pwd,'Satellite_Attitude'))
gains = reaction_wheel_gains(6,'Balanced');
cfg = attitude_setup('LQI','attitude_step',12,'Fast');
results = test_attitude('simulink',cfg);
```

The standalone PID metrics script and LQR/LQI setup scripts use the same catalog. Set `motorVoltage` and `gainProfile` in the MATLAB workspace before running a script to select another design. Each spacecraft run records the source workbook, profile, and trial for its gains.

Use `result = tune_outer_pd(cfg);` to tune the spacecraft's outer PD gains with the motor, controller, and profile in `cfg`. When a feasible design is found, `result.BestConfig` contains its gains and tuning maneuver for replay with `test_attitude_simple`.

For an attitude step, `PointingSettled_s` records when pointing error and body rate first satisfy the pointing hold. The PD controller then holds the target while the four wheel references spin down. `ManeuverCompletion_s` is the elapsed time from the command until pointing and all four measured wheel speeds satisfy their limits for the final hold. By default the wheel limit is 1 rpm and the final hold is 1 s. Change them through `cfg.spinDown.WheelSpeedBand_rpm` and `cfg.spinDown.HoldTime_s`. The completion time is `NaN` if the run ends without meeting both conditions.

## Current scope and limitations

This is a developing simulation and learning project. Results depend on the motor parameters, spacecraft inertia, wheel-axis geometry, controller gains, solver settings, and test conditions used. Confirm geometry and inertia assumptions against their original sources before drawing design conclusions.

The current models and results should not be interpreted as hardware or flight validation. The spacecraft test configuration described in `attitude\_setup.m` uses zero external disturbance torque by default; additional effects and operating conditions can be added in future work.



For development updates and design decisions, see the \[project log](PROJECT\_LOG.md).

