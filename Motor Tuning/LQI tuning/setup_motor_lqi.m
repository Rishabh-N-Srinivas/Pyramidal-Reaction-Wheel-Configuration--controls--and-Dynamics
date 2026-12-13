%% Prepare the selected LQI controller and plant for LQI_tuning.slx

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
A_speed = A_motor(2:3,2:3);
B_speed = B_motor(2:3,:);
C_speed = [1 0];
plant_speed = ss(A_speed,B_speed,C_speed,0);

%% Cached LQI design weights and gains
omega_scale = Target_speed;
current_scale = Vmax/motor.resistance;
integral_time_scale = 0.05;
integral_scale = omega_scale*integral_time_scale;
q_omega = gainInfo.Design.LQI.q_omega;
q_current = gainInfo.Design.LQI.q_current;
q_integral = gainInfo.Design.LQI.q_integral;
r_voltage = gainInfo.Design.LQI.r_voltage;
Q_lqi = diag([q_omega/omega_scale^2, q_current/current_scale^2, ...
    q_integral/integral_scale^2]);
R_lqi = r_voltage/Vmax^2;
K_omega_LQI = wheelGains.LQI.K_omega;
K_current_LQI = wheelGains.LQI.K_current;
K_integral_LQI = wheelGains.LQI.K_integral;
Kaw_LQI = wheelGains.LQI.Kaw;
Taw_LQI = 1/Kaw_LQI;
K_LQI = [K_omega_LQI,K_current_LQI,-K_integral_LQI];

%% Unsaturated reference-to-speed model
A_aug = [A_speed,zeros(2,1);-C_speed,0];
B_aug = [B_speed;0];
B_reference = [0;0;1];
C_aug = [C_speed,0];
A_closed = A_aug-B_aug*K_LQI;
poles_LQI = eig(A_closed);
speed_closed_LQI = ss(A_closed,B_reference,C_aug,0);

fprintf('\nSelected motor: %s, %s profile\n',motor.name,gainInfo.Profile);
disp(table(K_omega_LQI,K_current_LQI,K_integral_LQI,Kaw_LQI));
disp('Unsaturated speed/current/integral closed-loop poles:'); disp(poles_LQI);
fprintf('Nominal reference-to-speed DC gain: %.12g\n',dcgain(speed_closed_LQI));

% Suggested model name: LQI_tuning.slx. Keep existing omega/current/voltage
% logging; also log speed_error and integral_voltage when debugging.
% No unknown load or current limit is added to the motor model by this script.
% Docs: https://www.mathworks.com/help/control/ref/ss.lqi.html
% https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html
