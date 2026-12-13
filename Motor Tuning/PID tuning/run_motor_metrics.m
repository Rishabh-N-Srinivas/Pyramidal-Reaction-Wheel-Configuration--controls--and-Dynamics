%% Run the PID speed-step test using the shared gain catalog
% Uses radians/second throughout the feedback loop. Starts from rest.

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

target_tf = motor.omega_tf;
current_tf = motor.current_tf;

Kp = wheelGains.PID.Kp;
Ki = wheelGains.PID.Ki;
Kd = wheelGains.PID.Kd;
N = wheelGains.PID.N;
b = wheelGains.PID.b;
Ff = wheelGains.PID.Ff;
Kaw = wheelGains.PID.Kaw;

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
stepTime = str2double(get_param([modelName '/Step'],'Time'));
afterStep = t >= stepTime;
assert(nnz(afterStep) >= 2,'The speed log must cover the Step block command.');
S = stepinfo(omega(afterStep),t(afterStep)-stepTime,Target_speed,0, ...
    'SettlingTimeThreshold',0.02);
settlingInstant = stepTime + S.SettlingTime;
energy_J = NaN;
if isfinite(settlingInstant) && settlingInstant < t(end)
    % Integrate on the simulation clock, from the command to settling.
    te = unique([stepTime; v.Time(v.Time > stepTime & v.Time < settlingInstant); ...
        i.Time(i.Time > stepTime & i.Time < settlingInstant); settlingInstant]);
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

