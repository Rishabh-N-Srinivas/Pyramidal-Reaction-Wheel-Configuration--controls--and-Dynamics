%% Prepare the selected LQR controller and plant for LQR_tuning.slx

% Set motorVoltage and gainProfile in the workspace before running this script.
% Defaults are 6 V and Balanced.
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(fullfile(projectFolder,'Satellite_Attitude'));
if ~exist('motorVoltage','var'), motorVoltage = 6; end
if ~exist('gainProfile','var'), gainProfile = 'Balanced'; end
[wheelGains,gainInfo,motor] = reaction_wheel_gains(motorVoltage,gainProfile);

Target_speed = gainInfo.TargetSpeed;
Vmax = motor.max_voltage;
Vmin = -Vmax;

%% Full motor plant and speed/current design states
ss_model = motor.ss_model;
[A_motor,B_motor,C_motor,D_motor] = ssdata(ss_model);
A_lqr = A_motor(2:3,2:3);
B_lqr = B_motor(2:3,:);
C_speed = [1 0];

%% Cached LQR design weights and gains
omega_scale = Target_speed;
current_scale = Vmax/motor.resistance;
q_omega = gainInfo.Design.LQR.q_omega;
q_current = gainInfo.Design.LQR.q_current;
r_voltage = gainInfo.Design.LQR.r_voltage;
Q_lqr = diag([q_omega/omega_scale^2, q_current/current_scale^2]);
R_lqr = r_voltage/Vmax^2;
K_omega = wheelGains.LQR.K_omega;
K_current = wheelGains.LQR.K_current;
Nbar_LQR = wheelGains.LQR.Nbar;
K_LQR = [K_omega,K_current];

%% Unsaturated reference-to-speed model
A_closed = A_lqr-B_lqr*K_LQR;
poles_LQR = eig(A_closed);
speed_closed_LQR = ss(A_closed,B_lqr*Nbar_LQR,C_speed,0);

fprintf('\nSelected motor: %s, %s profile\n',motor.name,gainInfo.Profile);
disp(table(K_omega,K_current,Nbar_LQR));
disp('Unsaturated closed-loop speed/current poles:'); disp(poles_LQR);
fprintf('Nominal reference-to-speed DC gain: %.12g\n',dcgain(speed_closed_LQR));

% Simulink wiring:
% Step -> gain Nbar_LQR -> positive input of a Sum with signs +--.
% Sum -> Saturation [Vmin,Vmax] -> full motor State-Space -> Demux (3).
% Demux port 1: theta -> Terminator or Scope.
% Demux port 2: omega -> gain K_omega -> second (negative) Sum input.
% Demux port 3: current -> gain K_current -> third (negative) Sum input.
% Log omega, current, and the Saturation output named voltage.
%
% LQR optimality concerns a quadratic cost in state/input deviations for
% the unsaturated linear model. It does not directly minimize integral(V*I).
% Nbar provides nominal tracking. Unknown loads/model errors may leave a
% steady-state offset; integral augmentation (LQI) can address that later.
% A physical implementation must measure or estimate speed and current.
% Docs: https://www.mathworks.com/help/control/ref/lti.lqr.html
% https://www.mathworks.com/help/simulink/slref/statespace.html
