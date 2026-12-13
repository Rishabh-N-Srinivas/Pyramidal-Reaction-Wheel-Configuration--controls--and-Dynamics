function results = test_attitude_simple(cfg)
% TEST_ATTITUDE_SIMPLE
%
% Simple Simulink tests for the reaction-wheel spacecraft model.
%
% Examples:
%
%   results = test_attitude_simple;
%
%   cfg = attitude_setup();
%   cfg.controllersToTest = {'PID'};
%   cfg.AttitudeCases_deg = [10 0 0];
%   results = test_attitude_simple(cfg);
%
% Requirements:
%   - satellite_attitude.slx in the attitude folder
%   - attitude_setup.m
%   - attitude_dynamics.m
%   - Motor.m and motor_setup.m in the parent folder
%
% Required logged vector signals:
%   q, q_ref, body_rate, wheel_speed, wheel_reference,
%   current, voltage, energy_drawn, spin_down_active
%
% This is a simpler routine test. Use the original test_attitude.m
% for its physics self-test, reference engine, and detailed checks.

%% 1. Load configuration if one was not supplied

if nargin < 1 || isempty(cfg)
    cfg = attitude_setup();
end

assert(isfile(cfg.modelFile), ...
    'Cannot find the Simulink model: %s', cfg.modelFile);

load_system(cfg.modelFile);

%% 2. Select the tests
%
% Each controller runs:
%   - one wheel-speed step
%   - each attitude maneuver in cfg.AttitudeCases_deg

controllerNames = cfg.controllersToTest;
attitudeCases = cfg.AttitudeCases_deg;

runNumber = 0;
runs = {};
summaryRows = {};

%% 3. Run each controller and case

for controllerIndex = 1:numel(controllerNames)

    controller = controllerNames{controllerIndex};

    for caseIndex = 0:size(attitudeCases,1)

        % Start each simulation with the configuration provided by the user.
        runCfg = cfg;

        if caseIndex == 0

            scenario = 'wheel_step';
            caseName = 'WheelStep';

        else

            scenario = 'attitude_step';
            caseName = sprintf('Attitude%d', caseIndex);

            % One row represents one rotation vector in degrees.
            runCfg.TargetRotation_deg = attitudeCases(caseIndex,:).';

        end

        % Select controller and generate the scenario reference signals.
        [runCfg,P,Outer] = attitude_setup( ...
            controller, scenario, runCfg);

        fprintf('\nRunning: %s | %s\n', controller, caseName);

        %% 4. Provide variables and solver settings to Simulink

        input = Simulink.SimulationInput(runCfg.modelName);

        input = input.setVariable('cfg', runCfg);
        input = input.setVariable('P', P);
        input = input.setVariable('Outer', Outer);

        input = input.setModelParameter( ...
            'StopTime', num2str(runCfg.StopTime,16), ...
            'SolverType', 'Variable-step', ...
            'Solver', 'ode15s', ...
            'MaxStep', num2str(runCfg.MaxStep,16), ...
            'RelTol', num2str(runCfg.RelTol,16), ...
            'AbsTol', num2str(runCfg.AbsTol,16), ...
            'SignalLogging', 'on', ...
            'SignalLoggingName', 'logsout', ...
            'DatasetSignalFormat', 'timeseries', ...
            'ReturnWorkspaceOutputs', 'on');

        out = sim(input);

        %% 5. Read results and calculate metrics

        run = readSignals(out, runCfg);

        run.Controller = controller;
        run.Case = caseName;
        run.Scenario = scenario;
        run.cfg = runCfg;

        [run, row] = calculateMetrics(run);

        %% 6. Store and display results

        runNumber = runNumber + 1;

        runs{runNumber,1} = run;
        summaryRows{runNumber,1} = row;

        disp(row);

        if cfg.MakePlots
            plotRun(run);
        end

    end
end

%% 7. Return all results

results.Summary = vertcat(summaryRows{:});
results.Runs = runs;

fprintf('\nAll requested tests are complete.\n');
fprintf('Use results.Summary to view the comparison table.\n');
fprintf('Use results.Runs{1}, results.Runs{2}, etc. for traces.\n');

end


%% ========================================================================
% READ LOGGED SIMULINK SIGNALS
% ========================================================================

function run = readSignals(out,cfg)

assert(any(strcmp(who(out),'logsout')), ...
    'No logsout found. Enable Simulink signal logging.');

logs = out.logsout;

names = { ...
    'q', ...
    'q_ref', ...
    'body_rate', ...
    'wheel_speed', ...
    'wheel_reference', ...
    'current', ...
    'voltage', ...
    'energy_drawn'};

widths = [4 4 3 4 4 4 4 4];

signalTime = cell(size(names));
signalData = cell(size(names));

% Include the command time and simulation boundaries.
commonTime = [0; cfg.StepTime; cfg.StopTime];

for k = 1:numel(names)

    name = names{k};

    assert(any(strcmp(logs.getElementNames,name)), ...
        'Missing logged signal: %s',name);

    signal = logs.getElement(name).Values;

    assert(isa(signal,'timeseries'), ...
        '%s must be logged as a numeric timeseries.',name);

    t = double(signal.Time(:));
    y = double(signal.Data);

    % Simulink may store time in the last dimension.
    if ~signal.IsTimeFirst
        n = ndims(y);
        y = permute(y,[n,1:n-1]);
    end

    assert(numel(t) >= 2 && size(y,1) == numel(t), ...
        'Cannot read the time dimension for %s.',name);

    y = reshape(y,numel(t),[]);

    assert(size(y,2) == widths(k), ...
        '%s should have %d elements.',name,widths(k));

    assert(all(isfinite(t)) && all(isfinite(y(:))), ...
        '%s contains nonfinite values.',name);

    % Remove repeated timestamps.
    [t,keep] = unique(t,'last');
    y = y(keep,:);

    assert(t(1) <= 1e-9 && t(end) >= cfg.StopTime-1e-9, ...
        'Log %s for the entire simulation; check point limits.',name);

    signalTime{k} = t;
    signalData{k} = y;

    commonTime = [commonTime; t]; %#ok<AGROW>
end

% Use a common time vector so the signals can be compared.
commonTime = unique(commonTime);
commonTime = commonTime( ...
    commonTime >= 0 & commonTime <= cfg.StopTime);

run.time = commonTime;
run.spin_down_time = attitude_spin_down_time(logs);
run.spin_down_active = commonTime>=run.spin_down_time;

for k = 1:numel(names)

    name = names{k};
    method = 'linear';

    % Quaternion command is a held step.
    if strcmp(name,'q_ref')
        method = 'previous';
    end

    % Direct wheel-step references are also held steps.
    if strcmp(name,'wheel_reference') && ~cfg.UseAttitude
        method = 'previous';
    end

    run.(name) = interp1( ...
        signalTime{k}, signalData{k}, ...
        commonTime, method, 'extrap');

end

end


%% ========================================================================
% CALCULATE A SMALL SET OF METRICS
% ========================================================================

function [run,row] = calculateMetrics(run)

cfg = run.cfg;
P = cfg.P;
t = run.time;

%% 1. Quaternion pointing error

qNorm = vecnorm(run.q,2,2);
qRefNorm = vecnorm(run.q_ref,2,2);

assert(all(qNorm > 0) && all(qRefNorm > 0), ...
    'Quaternion signals must not contain zero vectors.');

q = run.q ./ qNorm;
qRef = run.q_ref ./ qRefNorm;

% q and -q describe the same orientation.
quaternionDot = abs(sum(q.*qRef,2));
quaternionDot = min(max(quaternionDot,0),1);

run.attitudeError_deg = ...
    2*acos(quaternionDot)*180/pi;

run.bodyRate_deg_s = ...
    vecnorm(run.body_rate,2,2)*180/pi;

run.wheelSpeed_rpm = ...
    run.wheel_speed*60/(2*pi);

run.wheelReference_rpm = ...
    run.wheel_reference*60/(2*pi);

%% 2. Energy and peak electrical values

afterStep = t >= cfg.StepTime;
firstAfterStep = find(afterStep,1,'first');

% Energy is calculated by the Simulink wheel subsystems as the integral
% of max(voltage*current,0).
energyStart = run.energy_drawn(firstAfterStep,:);
energyEnd = run.energy_drawn(end,:);

totalEnergy = sum(energyEnd-energyStart);

peakCurrent = max(abs(run.current(afterStep,:)),[],'all');
peakVoltage = max(abs(run.voltage(afterStep,:)),[],'all');
peakWheelRpm = max(abs(run.wheelSpeed_rpm(afterStep,:)),[],'all');

%% 3. Momentum check

% Momentum in body coordinates:
% H_body = J_locked*omega + G*Jwheel*Omega

wheelMomentum = run.wheel_speed .* P.Jwheel.';

Hbody = ...
    (P.J_locked*run.body_rate.').' ...
    + (P.G*wheelMomentum.').';

% Rotate body-coordinate vectors into inertial coordinates.
HInertial = rotateBodyToInertial(q,Hbody);

externalBody = repmat( ...
    cfg.tauExternal.', numel(t), 1);

externalInertial = rotateBodyToInertial(q,externalBody);

% External angular impulse in inertial coordinates.
externalImpulse = cumtrapz(t,externalInertial);

momentumResidual = ...
    HInertial - HInertial(1,:) - externalImpulse;

run.HInertial = HInertial;
run.momentumResidual = momentumResidual;

maxMomentumResidual = ...
    max(vecnorm(momentumResidual,2,2));

maxQuaternionNormError = max(abs(qNorm-1));

%% 4. Attitude settling time

settlingTime = NaN;

if strcmp(run.Scenario,'attitude_step')

    angleBand = max( ...
        cfg.metrics.AttitudeAbsBand_deg, ...
        cfg.metrics.SettlingFraction ...
            *norm(cfg.TargetRotation_deg));

    rateBand = cfg.metrics.BodyRateBand_deg_s;

    tAfter = t(afterStep)-cfg.StepTime;

    inside = ...
        run.attitudeError_deg(afterStep) <= angleBand ...
        & run.bodyRate_deg_s(afterStep) <= rateBand;

    lastOutside = find(~inside,1,'last');

    if isempty(lastOutside)

        candidate = tAfter(1);

    elseif lastOutside < numel(tAfter)

        candidate = tAfter(lastOutside+1);

    else

        candidate = NaN;

    end

    % Require enough remaining time to demonstrate the hold interval.
    if isfinite(candidate) && ...
            tAfter(end)-candidate >= cfg.metrics.AttitudeHold_s

        settlingTime = candidate;

    end

end

[run.PointingSettled_s,run.ManeuverCompletion_s,run.FinalMaxWheelSpeed_rpm] = ...
    attitude_maneuver_metrics(t,run.attitudeError_deg,run.bodyRate_deg_s, ...
        run.wheel_speed,run.spin_down_time,cfg);

%% 5. Make one readable table row

row = table( ...
    string(run.Controller), ...
    string(run.Case), ...
    settlingTime, ...
    run.PointingSettled_s, ...
    run.ManeuverCompletion_s, ...
    run.FinalMaxWheelSpeed_rpm, ...
    run.attitudeError_deg(end), ...
    run.bodyRate_deg_s(end), ...
    peakWheelRpm, ...
    peakCurrent, ...
    peakVoltage, ...
    totalEnergy, ...
    maxMomentumResidual, ...
    maxQuaternionNormError, ...
    'VariableNames', { ...
        'Controller', ...
        'Case', ...
        'AttitudeSettling_s', ...
        'PointingSettled_s', ...
        'ManeuverCompletion_s', ...
        'FinalMaxWheelSpeed_rpm', ...
        'FinalAttitudeError_deg', ...
        'FinalBodyRate_deg_s', ...
        'PeakWheelSpeed_rpm', ...
        'PeakCurrent_A', ...
        'PeakVoltage_V', ...
        'DrawnMotorEnergy_J', ...
        'MaxMomentumResidual_Nms', ...
        'MaxQuaternionNormError'});

end


%% ========================================================================
% ROTATE BODY VECTORS INTO INERTIAL COORDINATES
% ========================================================================

function vInertial = rotateBodyToInertial(q,vBody)

% Scalar-first Hamilton quaternion, body-to-inertial.
qVector = q(:,2:4);
qScalar = q(:,1);

vInertial = vBody + ...
    2*cross(qVector, ...
        cross(qVector,vBody,2) + qScalar.*vBody,2);

end


%% ========================================================================
% PLOT ONE SIMULATION
% ========================================================================

function plotRun(run)

t = run.time;

figure('Name', ...
    sprintf('%s | %s',run.Controller,run.Case));

tiledlayout(2,2);

nexttile;
plot(t,run.attitudeError_deg,'LineWidth',1.3);
ylabel('Attitude error (deg)');
xlabel('Time (s)');
title('Pointing error');
grid on;

nexttile;
plot(t,run.body_rate*180/pi,'LineWidth',1.2);
ylabel('Body rate (deg/s)');
xlabel('Time (s)');
title('Spacecraft angular velocity');
legend('\omega_x','\omega_y','\omega_z');
grid on;

nexttile;
plot(t,run.wheelSpeed_rpm,'LineWidth',1.2);
hold on;
plot(t,run.wheelReference_rpm,'--','LineWidth',0.8);
ylabel('Speed (rpm)');
xlabel('Time (s)');
title('Wheel speeds and references');
if isfinite(run.PointingSettled_s)
    xline(run.cfg.StepTime+run.PointingSettled_s,':','Pointing settled');
end
if isfinite(run.ManeuverCompletion_s)
    xline(run.cfg.StepTime+run.ManeuverCompletion_s,':','Maneuver complete');
end
grid on;

nexttile;
plot(t,run.voltage,'LineWidth',1.2);
ylabel('Voltage (V)');
xlabel('Time (s)');
title('Applied motor voltages');
grid on;

end