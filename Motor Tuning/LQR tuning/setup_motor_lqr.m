%% Run before simulating your hand-built continuous-time LQR motor model.
% motor_setup.m and Motor.m must be on the MATLAB path.
% This script defines variables only; it does not edit the Simulink model.
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(projectFolder);
motor_setup;

%% Reference and actuator limits
Target_speed = 3000*2*pi/60; % rad/s: use exactly this name in the Step block
Vmax = motor_6v.max_voltage;
Vmin = -Vmax;

%% Full motor model from your class: x = [theta; omega; current]
ss_model = motor_6v.ss_model;
[A_motor,B_motor,C_motor,D_motor] = ssdata(ss_model);
% Native State-Space block: A_motor, B_motor, C_motor, D_motor.
% Initial conditions: [0;0;0]. Demux its output into three scalar signals.

%% Speed-control model: x_speed = [omega; current]
% Position does not affect speed/current dynamics, so retain states 2 and 3.
A_lqr = A_motor(2:3,2:3); % 2-by-2
B_lqr = B_motor(2:3,:);   % 2-by-1
C_speed = [1 0];         % 1-by-2: selects omega from x_speed
assert(rank(ctrb(A_lqr,B_lqr)) == 2,'Speed model is not controllable.');

%% Starting design weights (adjust these later; these are not tuned optima)
omega_scale = Target_speed;
current_scale = Vmax/motor_6v.resistance;
q_omega = 1;      % Speed-state weight
q_current = 0.1;  % Current-state weight
r_voltage = 0.1; % Voltage-effort weight
Q_lqr = diag([q_omega/omega_scale^2, q_current/current_scale^2]);
R_lqr = r_voltage/Vmax^2;

%% Feedback gains: Vrequested = Nbar_LQR*reference - K_LQR*[omega;current]
[K_LQR,~,poles_LQR] = lqr(A_lqr,B_lqr,Q_lqr,R_lqr);
K_omega = K_LQR(1);
K_current = K_LQR(2); % This is current feedback, not integral action.

%% Reference scaling for unity nominal DC gain from reference to omega
A_closed = A_lqr-B_lqr*K_LQR;
Nbar_LQR = -1/(C_speed*(A_closed\B_lqr));
speed_closed_LQR = ss(A_closed,B_lqr*Nbar_LQR,C_speed,0);
% speed_closed_LQR is the UNSATURATED reference->speed model for analysis.
% Use the full motor State-Space block plus explicit gains and Saturation
% in Simulink, rather than putting speed_closed_LQR inside that feedback loop.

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
