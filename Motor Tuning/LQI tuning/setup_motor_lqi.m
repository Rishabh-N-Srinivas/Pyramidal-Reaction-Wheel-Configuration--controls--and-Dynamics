%% LQI constants for a hand-built LQI_tuning.slx model.
% This script sets variables only. Build/configure the Simulink blocks by hand.
% motor_setup.m and Motor.m must be on the path, normally one folder above.
addpath(fileparts(fileparts(mfilename('fullpath'))));
motor_setup; % May call clear: keep the motor-selection line below this call.

motor = motor_6v; % CHANGE ONLY THIS LINE to motor_12v to select the other motor.

%% Reference and physical motor model
Target_speed = 3000*2*pi/60; % rad/s; Step block time 1, initial 0
Vmax = motor.max_voltage;
assert(isscalar(Vmax) && isfinite(Vmax) && Vmax > 0, ...
    'Supply max_voltage when creating each Motor object in motor_setup.');
Vmin = -Vmax;
ss_model = motor.ss_model;
[A_motor,B_motor,C_motor,D_motor] = ssdata(ss_model);
% Simulation plant: ss_model (LTI System), or the four full motor matrices
% (State-Space). Demux outputs: theta, omega, current. Initial states all zero.

%% Design plant: two states [omega;current], with speed as its ONLY output
A_speed = A_motor(2:3,2:3);
B_speed = B_motor(2:3,:);
C_speed = [1 0];
plant_speed = ss(A_speed,B_speed,C_speed,0);
% Do not pass the full three-output motor model to lqi: that would add an
% error integrator for EACH output, rather than just one for speed error.

%% LQI cost weights: states [omega;current;z], where z_dot = reference-omega
omega_scale = Target_speed;
current_scale = Vmax/motor.resistance;
integral_time_scale = 0.05; % s: fixed normalization, NOT an integrator setting
integral_scale = omega_scale*integral_time_scale; % rad
q_omega = 1;
q_current = 0.1;
q_integral = 1;
r_voltage = 0.1;
Q_lqi = diag([q_omega/omega_scale^2, q_current/current_scale^2, ...
    q_integral/integral_scale^2]);
R_lqi = r_voltage/Vmax^2;

%% Compute all gains together; do not reuse the previous LQR gains
[K_LQI,~,poles_LQI] = lqi(plant_speed,Q_lqi,R_lqi);
% MATLAB's convention: Vrequested = -K_LQI*[omega;current;z].
K_omega_LQI = K_LQI(1);
K_current_LQI = K_LQI(2);
K_integral_LQI = -K_LQI(3); % Positive coefficient multiplying integral(error).
assert(K_integral_LQI > 0 && all(real(poles_LQI) < 0), ...
    'Check motor sign conventions and LQI design.');

%% Anti-windup for an integrator whose OUTPUT is a voltage contribution
Taw_LQI = 0.02;        % s: starting tracking time, not an optimized value
Kaw_LQI = 1/Taw_LQI;  % 1/s
% Implement exactly this ordering in Simulink:
% error -> gain K_integral_LQI -> Sum(++) -> Integrator -> integral_voltage.
% The other Sum(++) input is Kaw_LQI*(Vlimited-Vrequested).
% Thus integral_voltage_dot = K_integral_LQI*error
%                             + Kaw_LQI*(Vlimited-Vrequested).
% Main voltage command: integral_voltage - K_omega_LQI*omega
%                                         - K_current_LQI*current.
% Main Sum signs: +--. Keep Saturation [Vmin,Vmax] after the main Sum.
% Reference connects to the error Sum, with no Nbar_LQR reference branch.
% Set the controller Integrator initial condition to 0.
%
% Placing the integral gain BEFORE the Integrator makes its output volts,
% which keeps the anti-windup gain consistent with your previous PID wiring.
% Moving the gain AFTER the Integrator requires rescaling the anti-windup.

%% Unsaturated analysis model (NOT the plant block in Simulink)
A_aug = [A_speed,zeros(2,1); -C_speed,0];
B_aug = [B_speed;0];
B_reference = [0;0;1];
C_aug = [C_speed,0];
speed_closed_LQI = ss(A_aug-B_aug*K_LQI,B_reference,C_aug,0);
% This analysis model uses z = integral(speed error). The voltage-integrator
% implementation above is equivalent without saturation, with vI=K_integral*z.

fprintf('\nSelected motor: %s\n',motor.name);
disp(table(K_omega_LQI,K_current_LQI,K_integral_LQI,Kaw_LQI));
disp('Unsaturated speed/current/integral closed-loop poles:'); disp(poles_LQI);
fprintf('Nominal reference-to-speed DC gain: %.12g\n',dcgain(speed_closed_LQI));

% Suggested model name: LQI_tuning.slx. Keep existing omega/current/voltage
% logging; also log speed_error and integral_voltage when debugging.
% These weights are starting values, not tuned gains or a saturation guarantee.
% No unknown load or current limit is added to the motor model by this script.
% Docs: https://www.mathworks.com/help/control/ref/ss.lqi.html
% https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html
