%% Located in "Motor Tuning", with motor_setup.m and Motor.m one folder above.
% Uses radians/second throughout the feedback loop. Starts from rest.
clear; clc;

%% Initialize motors using the setup script in the parent folder
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(projectFolder);
motor_setup;

% motor_setup calls clear, so define these paths AFTER running it.
tuningFolder = fileparts(mfilename('fullpath'));
target_tf = motor_6v.omega_tf; % voltage -> speed
current_tf = motor_6v.current_tf;

%% Controller constants: starting gains, not retuned for this model
Kp = 0.0587165113301753;
Ki = 0.690049616376196;
Kd = 1.47554594650596e-7;
N = 50;                      % derivative filter bandwidth, rad/s
b = 1;                       % proportional setpoint weight, NOT motor damping
Ff = 1/dcgain(target_tf);     % steady-state voltage/speed feedforward
Kaw = Ki/Kp;                 % anti-windup tracking rate, 1/s
Target_speed = 3000*2*pi/60;   % 3000 rpm converted to rad/s
Vmax = motor_6v.max_voltage;   % Maximum motor voltage, V
Vmin = -Vmax;                  % Minimum motor voltage, V


%% Configure your uploaded model (changes stay in memory unless you save it)
modelName = 'PID_tuning';
modelFile = fullfile(tuningFolder, [modelName '.slx']);
load_system(modelFile);
out = sim(modelName);

%% Response metrics and electrical energy up to 2% settling
w = out.logsout.get('omega').Values;
v = out.logsout.get('voltage').Values;
i = out.logsout.get('current').Values;
t = w.Time; omega = squeeze(w.Data);
S = stepinfo(omega,t,Target_speed,0,'SettlingTimeThreshold',0.02);
energy_J = NaN;
if isfinite(S.SettlingTime) && S.SettlingTime < t(end)
    % Include both electrical signals' sample times and the settling instant.
    te = unique([0; v.Time(v.Time < S.SettlingTime); ...
        i.Time(i.Time < S.SettlingTime); S.SettlingTime]);
    ve = interp1(v.Time,squeeze(v.Data),te);
    ie = interp1(i.Time,squeeze(i.Data),te);
    energy_J = trapz(te,ve.*ie); % net electrical energy at motor terminals
else
    warning('Target did not settle during this run; extend StopTime or adjust gains.');
end
results = table(S.RiseTime,S.SettlingTime,energy_J,S.Overshoot, ...
    'VariableNames',{'RiseTime_s','SettlingTime_s','EnergyToSettle_J','Overshoot_pct'});
disp(results);

%% Calculate electrical power
% Match voltage samples to the current signal's time points.
t = i.Time;
current = squeeze(i.Data);
voltage = interp1(v.Time, squeeze(v.Data), t);
power = voltage .* current;  % W

%% Plot speed, power, and current
figure;
tiledlayout(2,2);

nexttile;
plot(w.Time, squeeze(w.Data), 'LineWidth', 1.5);
ylabel('\omega (rad/s)');
title('Motor response');
grid on;

nexttile;
plot(t, power, 'LineWidth', 1.5);
ylabel('Power (W)');
grid on;

nexttile;
plot(t, current, 'LineWidth', 1.5);
ylabel('Current (A)');
xlabel('Time (s)');
grid on;

nexttile;
plot(t, voltage, 'LineWidth', 1.5);
ylabel('Voltage (V)');
xlabel('Time (s)');
grid on;

