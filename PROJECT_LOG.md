# Reaction Wheel Dynamics and Controls · Project Log

I started with a single question about a motor: if I apply a voltage, how quickly will the flywheel spin up? I built a MATLAB model for two motor variants, tuned three wheel-speed controllers in Simulink, and then used four of those wheels to simulate how a spacecraft turns and settles at a commanded attitude.

## Engineering log

### Nov 12, 2026 · From motor voltage to spacecraft torque

I started with four inward-facing wheels at the corners of a 90 mm square. I wanted to predict how a voltage applied to one motor would turn the spacecraft. I wrote the motor equations in terms of wheel speed and current, then connected wheel acceleration to torque through $\dot h_i=J_{w,i}\dot\Omega_i$. That distinction mattered when I drew the spacecraft loop. A wheel can be spinning steadily and storing momentum while producing zero change in its axial momentum.

### Nov 13 · Setting up the motor comparison

I organized the FAULHABER 1509T006B and 1509T012B data side by side. The 6 V winding has 22 Ω resistance and 570 µH inductance. The 12 V winding has 92.7 Ω and 2,282 µH. I set up two questions for the comparison. How do the windings respond to the same 1 V input? How much energy does each draw to reach the same wheel speed under its own supply limit? The first question led to step and frequency-response plots. The second needed a target speed, a settling criterion, and a common time window. *`Reaction Wheel Constants.xlsx` and `Motor_Characterization.m`.*

### Nov 16 · Testing classical tuning methods

I compared PI, filtered PD, and filtered PID for speed and position control on both windings. The results table contains 32 controller and tuning combinations, including unsuccessful cases. On the 6 V speed step, the pole-placement PI settled in 251 ms with 9.86% overshoot. The numerically tuned PI settled in 49.2 ms with less than 0.001% overshoot. Its drawn energy increased from 40.9 to 55.2 mJ. The ideal speed plant had no finite ultimate gain for the Ziegler–Nichols test, which explains the blank speed-loop results for that method. *`tuning_results.csv`.*

### Nov 16 · Choosing LQR for the first CubeSat model

I wanted a wheel model I could reuse inside another simulation. I set up three 6 V transfer functions whose input is commanded speed and whose output is actual speed. Looking at their step responses, I picked LQR as my starting point for the CubeSat. These linear responses showed tracking behavior. Comparing peak current and energy under the ±6 V supply limit needed the voltage-limited motor models. *“Build Simulink Tuning Models.” See `motor_controllers_6V.m`.*

### Nov 17–18 · Connecting four wheel axes to three body axes

I worked through $H_B=J_{\mathrm{locked}}\omega_B+G h$ and the rotating-frame term $\omega_B\times H_B$. Each column of $G$ represents one shaft in body coordinates, so accelerating one tilted wheel generally changes more than one component of body rate. I also confirmed that the 6 V model’s spinning inertia already included the flywheel. The geometry discussion exposed an angle convention worth tracking. My early description put the shafts 54.7° above the XY plane. Equal projections on all three body axes require 35.264° above that plane. The December setup uses 35.3° above XY. The CAD drawing is still the reference needed to settle the physical angle. *“Reaction Wheel Dynamics Learning.”*

### Nov 19 · Designing a checkout that could catch a sign error

I planned eight cases before closing the attitude loop. Each wheel gets a positive speed pulse and a separate reversal while the other three receive zero command. For a wheel starting from rest, the initial body reaction should oppose its positive shaft direction. With zero external torque, total angular momentum in the inertial frame should remain constant through acceleration and braking. I also wanted to check quaternion norm and compare PID Energy with LQI Balanced on the same reversal. The saved checkout sheet has eight empty result rows. Those tests remain open in this log. *`reaction_wheel_offline_instructions.zip`, especially `wheel_checkout_log.csv`.*

### Nov 26 · What happens after the spacecraft reaches its target?

I wanted the spacecraft to brake as it approached the target, reduce wheel speeds where possible, and wait until the pointing error crossed a threshold before correcting again. With four wheels, a speed change in the null space of $G$ can redistribute wheel momentum while leaving its net body-frame contribution unchanged. If the spacecraft must end at rest with all wheels stopped, nonzero total angular momentum must be removed by an external torque. I kept hysteresis, magnetorquer unloading, and moving nadir or Sun references as separate design questions. The first spacecraft comparison uses fixed attitude commands. *“Reaction Wheel Dynamics Learning.”*

### Nov 27 · Choosing motor gains by maneuver requirements

I revisited my initial LQR choice with the 6 V, 3,000 rpm speed-step results. I compared three candidates from the same workbook so the energy and current figures refer to the same comparison. Energy here is positive energy drawn at the motor terminals over three seconds.

| 6 V wheel-speed controller | Settling time | Drawn energy | Peak current |
| --- | ---: | ---: | ---: |
| PID, Energy tune | 160.6 ms | 28.67 mJ | 0.104 A |
| LQI, Balanced tune | 139.3 ms | 30.34 mJ | 0.119 A |
| LQR, Fast tune | 33.6 ms | 59.81 mJ | 0.272 A |

LQI saved about 21 ms of settling time over PID for an additional 1.67 mJ. LQR settled in about one fifth of the PID time and drew just over twice its energy. That gave me a reason to carry all three controllers into the spacecraft comparison. A wheel-speed trace alone could not tell me how much energy four wheels would use to point the body. *“Compare Controllers.” See `Reaction Wheel Constants.xlsx`, `Sheet1`, 6 V rows for each controller.*

### Nov 27 · Building one wheel subsystem to use four times

I settled on one shared spacecraft attitude controller with selectable PID, LQR, or LQI inside each wheel. I worked through the scalar `Wheel1` subsystem before replicating it. Its two inputs are commanded relative speed and body acceleration projected onto its shaft. Its outputs include measured speed, current, requested and applied voltage, controller states, and energy drawn. Keeping both voltage signals lets me see when the controller asks for more than the supply can deliver. A missing `current` signal in the LQR tuner also made signal logging part of the model checkout. *“Find Motor Characteristics.” See `Satellite_Attitude_6V.zip`, `Satellite_Attitude/BUILD_MODEL.md`.*

### Dec 3 · Checking the allocation sign in Simulink

I traced the command from quaternion error through the outer PD controller to the four wheel references. The saved model uses `-P.Gpinv` to allocate requested body torque. The minus sign makes a positive body-torque request produce the opposite change in wheel momentum. I also traced the feedback in the other direction. The body model returns $G^T\dot\omega_B$ to the wheels so each motor accounts for the acceleration of its own housing. The review flagged the wheel-reference and PID-integral-voltage logs as signals to check when comparing runs. *`satellite_attitude.slx` and `attitude_dynamics.m`.*

### Dec 3 · Saving a spacecraft-level controller comparison

The three-controller Simulink run is recorded under `20261203_142057_643_simulink`. The comparison suite pairs a simultaneous four-wheel speed step with separate 10° attitude steps about X, Y, and Z, for 12 controller–case combinations. The wheel step measures how well each motor tracks. The attitude cases measure how quickly the body points and how much energy all four motors draw during that maneuver. The setup defaults to baseline inner-loop gains, with separate switches for loading tuned gains. The saved run configuration identifies which gains produced a given trace. *`Reaction_Wheel_Project_README.md`, `Satellite_Attitude/test_attitude.m`, and the timestamped results folder.*

### Dec 3 · Revising the outer PD tuning objective

I removed the explicit wheel-speed and body-rate penalties to focus the search on time to point and motor energy drawn during a slew. The revised tuner still reports peak wheel speed and final body rate. It defines settling as attitude error staying within 0.20° for two seconds. For replay, the workflow takes the selected `Kp` and `Kd` from `result.Best`, applies each gain on all three body axes, and passes the resulting run to `visualize_attitude_orbit.m`. The selected gain pair and its attitude-error trace are still open results. *“Reaction Wheel Dynamics Learning.” The search settings appear in section 10 below.*

### Dec 4–5 · Separating the simulation record from its GitHub figures

GitHub rejected my push because `all_results.mat` from the December 3 run was 115.47 MB. The file was already in the initial commit when I updated `.gitignore`. The recovery plan was to keep the raw run locally, remove that binary from the history being pushed, and publish the smaller metrics and figures. The last recorded Git state showed a clean working tree. A successful push is still unconfirmed. *December 4 GitHub Desktop screenshot and December 5 commit-history discussion.*

### Dec 5 · Documenting the path from motor model to attitude control

I put the motor derivation, controller tuning, CAD geometry, allocation, and attitude loop into one project log. The motor-class excerpt and the labeled wheel-axis diagram are in `docs/images/`. I still want a CAD view showing which plane defines the shaft angle, Simulink screenshots showing the feedback and voltage-limit paths, and a tuned attitude-error trace showing when the body enters the settling band. The handwritten derivation and open-loop MATLAB output table also have places in the technical sections below.

## 1. Deriving the motor transfer function

I used FAULHABER’s 1509-series data for the 6 V and 12 V motors to relate applied voltage to wheel speed. The electrical equation accounts for winding resistance, inductance, and back EMF. The mechanical equation accounts for motor torque, viscous damping, and the combined inertia of the rotor and flywheel. Eliminating current gave me the speed transfer function I used in MATLAB. [FAULHABER motor data](https://cdn.faulhaber.com/media/DAM/Documents/Datasheets%20Portfolio%20Collection/standard-datasheets-portfolio-en.pdf#page=176)

$$
\frac{\Omega(s)}{V(s)} =
\frac{K_t}{(Ls+R)(Js+b)+K_tK_b},
\qquad J=J_{\mathrm{rotor}}+J_{\mathrm{flywheel}}.
$$

I applied a 1 V step to each speed model and used `stepinfo` to characterize its response. The 6 V and 12 V labels identify the motor windings. Both received the same input in this test.

<!-- Add the derivation photo by removing the comment markers around the next line after saving the image. -->
<!-- ![My handwritten derivation of wheel speed from motor voltage](docs/images/motor-derivation.jpg) -->

| Open-loop response to a 1 V step | 6 V motor | 12 V motor |
| --- | ---: | ---: |
| Steady-state speed (rad/s) | — | — |
| Rise time, 10–90% (s) | — | — |
| Settling time, 2% band (s) | — | — |
| Overshoot (%) | — | — |

*Values to add from my characterization output.*

## 2. Making the motor model reusable in MATLAB

I defined a MATLAB class called `Motor` and created two objects, `motor_6v` and `motor_12v`. This let me switch windings without re-entering constants. Each object holds the speed, position, current, and charge transfer functions, as well as a state-space model with shaft position, speed, and current as states. [Motor class](Motor.m) · [Variant setup](motor_setup.m) · [Characterization script](Motor_Characterization.m)

![Excerpt from Motor.m showing how rotor and flywheel inertia enter the four transfer functions](docs/images/motor-code.png)

I can also query the speed model for its poles, each pole’s natural frequency and damping ratio, and the frequency of any oscillatory component. A real pole gives zero for that last quantity.

```matlab
motor_setup
G = motor_6v.omega_tf;       % Substitute motor_12v for the other winding
sys = motor_6v.ss_model;
[wn, zeta, p] = damp(G);     % Natural frequency (rad/s) and damping ratio per pole
wd = abs(imag(p));           % Damped angular frequency per pole (rad/s)
```

## 3. Building the wheel-speed controllers in Simulink

I built three models around the same problem: given a target wheel speed and a finite supply voltage, what voltage should the controller request?

| Model | How it commands the motor |
| --- | --- |
| [PID](Motor%20Tuning/PID%20tuning/PID_tuning.slx) | Combines speed feedback with integral action, a filtered derivative of measured speed, and feedforward from the reference. Anti-windup feeds the difference between requested and applied voltage back to the integrator. |
| [LQI](Motor%20Tuning/LQI%20tuning/LQI_tuning.slx) | Feeds back wheel speed and current and integrates the difference between commanded and measured speed. That integral gives the controller a way to correct a persistent tracking error. The model also includes anti-windup. |
| [LQR](Motor%20Tuning/LQR%20tuning/LQR_tuning.slx) | Feeds back wheel speed and current. A reference gain sets the nominal voltage needed to track a constant speed command. |

<!-- ![PID model showing the derivative filter, voltage limit, and anti-windup path](docs/images/pid-model.png) -->
<!-- ![LQI model showing the speed-error integrator and current feedback](docs/images/lqi-model.png) -->
<!-- ![LQR model showing reference scaling and both feedback paths](docs/images/lqr-model.png) -->

## 4. Tuning the motor controllers

I evaluated candidate settings by running the voltage-limited Simulink models on a 3,000 rpm speed command. The scripts scored rise time, settling time, overshoot, tracking error, peak power, and energy drawn at the motor terminals. I used three sets of scoring weights to explore the tradeoff between response speed and energy use.

| Tuning program | How it searches |
| --- | --- |
| [PID](Motor%20Tuning/PID%20tuning/tune_motor_pid.m) | Starts with designs from MATLAB’s `pidtune`, samples additional candidates, and refines the best starting point for each scoring profile with `fminsearch`. The search can vary the PID gains, derivative filter, setpoint weight, and anti-windup gain. |
| [LQI](Motor%20Tuning/LQI%20tuning/tune_motor_lqi.m) | Starts with a grid over the speed, current, and integrated-error weights. It adds random trials and uses `fminsearch` to refine those weights and the anti-windup gain. Each weight choice produces new state-feedback gains through `lqi`. |
| [LQR](Motor%20Tuning/LQR%20tuning/tune_motor_lqr.m) | Searches a grid of speed and current weights while holding the voltage weight fixed. For each candidate it solves `lqr`, recalculates reference scaling, and simulates the response. It uses `fminsearch` to refine promising settings. |

## 5. Comparing the starting response with the tuned response

For the tuning comparison, my baseline was the wheel running with its original feedback gains. This let me compare the same speed command before and after tuning. In the saved PID run, the balanced tune reached 90% speed in about the same time as the baseline, but it overshot much less and settled about four times sooner. The energy-focused tune took longer to rise and used about half the baseline energy over the same three-second window. [Saved PID comparison](Motor%20Tuning/PID%20tuning/motor_tuning_comparison.csv)

| PID settings | Rise time (ms) | Settling time (ms) | Overshoot (%) | Drawn energy (mJ) |
| --- | ---: | ---: | ---: | ---: |
| Starting gains | 28.0 | 168.2 | 6.410 | 58.79 |
| Balanced | 28.5 | 42.4 | 0.0016 | 56.96 |
| Energy-focused | 99.8 | 160.6 | 0.0264 | 28.67 |

<!-- ![Wheel speed versus time for the original and tuned gains on the same motor](docs/images/baseline-vs-tuned.png) -->

## 6. Learning how reaction wheels change spacecraft attitude

Moving from one motor to a spacecraft changed what I needed to control. A wheel spinning at constant speed stores angular momentum. To start turning a stationary spacecraft, the motor changes the wheel’s momentum and the body experiences a reaction torque in the opposite direction. To finish a pointing maneuver, the controller also has to slow the body down as it approaches the target.

## 7. Building the CAD assembly and defining the wheel directions

I created a CAD model of the four-wheel pyramid and used the locked assembly’s inertia about its center of mass in the spacecraft simulation. I represented each positive shaft direction with a unit vector in spacecraft body coordinates. In the model all four axes point inward and upward. The wheel numbering in the diagram matches the column order in `P.G`. The setup uses a shaft elevation of 35.3° above the body XY plane. I still need to cross-check that angle convention against the CAD drawing. [Geometry and inertia setup](Satellite_Attitude/attitude_setup.m)

![Top view of wheels W1 through W4 and side view of the positive shaft elevation](docs/images/wheel-axes.svg)

<!-- ![My four-wheel CAD assembly with the body axes and wheels W1 through W4 labeled](docs/images/wheel-cad.png) -->

## 8. Applying the attitude dynamics to my four-wheel assembly

I put the four shaft unit vectors into a $3\times4$ matrix $G$. Each wheel has one axial momentum, but the spacecraft equations need three body-axis components. Multiplying by $G$ converts those four scalars into their combined contribution. With wheel speeds measured relative to their housings, my model computes the total angular momentum in body coordinates as

$$
H_B = J_{\mathrm{locked}}\,\omega_B + G\,\mathrm{diag}(J_w)\,\Omega.
$$

Here $\omega_B$ is the three-axis body rate and $\Omega$ contains the four relative wheel speeds. The body dynamics use motor torque, wheel friction, and the rotating-frame term $\omega_B\times H_B$. I also feed $G^T\dot{\omega}_B$ back to the motors so each relative wheel acceleration accounts for the motion of its housing. [Coupled dynamics](Satellite_Attitude/attitude_dynamics.m)

## 9. Closing the spacecraft attitude loop with PD control

I used a quaternion to compare the current orientation with the target. The proportional term commands a restoring torque from the attitude error. The derivative term uses measured body rate to damp the rotation. With my error convention, the controller computes

$$
\tau_{\mathrm{cmd}}=-K_p(2\mathbf{q}_{e,v})-K_d\,\omega_B.
$$

Here $\mathbf{q}_{e,v}$ is the vector part of the sign-adjusted error quaternion $q_e=q_{\mathrm{ref}}^{-1}\otimes q$. After limiting the torque, I use $-G^{\dagger}\tau_{\mathrm{cmd}}$ to allocate the command across the four wheels. Dividing each wheel’s share by its inertia gives a reference acceleration. Integrating gives the speed reference that its motor controller tracks. [Spacecraft model](Satellite_Attitude/satellite_attitude.slx) · [MATLAB reference implementation](Satellite_Attitude/test_attitude.m)

## 10. Tuning the outer PD loop

I set up the outer-loop search to tune a scalar proportional gain and a scalar derivative gain shared across all three body axes. The December 3 tuner design starts from the baseline, samples candidate pairs in log space, and refines promising gains with `fminsearch`. The proposed ranges were $10^{-6}$ to $5\times10^{-4}$ for $K_p$ and $10^{-5}$ to $5\times10^{-3}$ for $K_d$. [Outer PD tuner](Satellite_Attitude/tune_outer_pd.m)

The tuning case uses a 300 s simulation with the rotation-vector command `[90; 90; 90]` in degrees. This is one rotation about the body diagonal. The three separate 10° axis tests in the comparison suite answer a different question. A candidate reaches the settling criterion when its attitude error stays at or below 0.20° for two seconds. For feasible candidates, the revised score gives equal weight to normalized settling time and drawn energy.

$$
S=\frac{t_{\mathrm{settle}}}{t_{\mathrm{available}}}
+\frac{E_{\mathrm{drawn}}}{E_{\mathrm{baseline}}}.
$$

The tuner retains momentum and quaternion checks and reports peak wheel speed and final body rate. Body rate also remains the feedback signal for the derivative term. To document the outcome, I still need the selected `result.Best.Kp` and `result.Best.Kd`, the measured settling time and energy, and the attitude-error trace from a replay with those gains.

<!-- ![Attitude error versus time for the selected outer PD gains](docs/images/attitude-pd.png) -->
