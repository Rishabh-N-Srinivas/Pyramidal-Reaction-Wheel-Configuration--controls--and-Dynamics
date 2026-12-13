function result = tune_outer_pd(cfg)
% TUNE_OUTER_PD
%
% Tune the spacecraft's outer PD controller for:
%   1. Fast maneuver completion after pointing and wheel spin-down
%   2. Low motor-terminal energy draw
%
% Candidates must hold pointing and bring all four wheels within the
% configured stop band while passing the physics checks. Both pointing
% settlement and maneuver completion are reported.
%
% The inner motor controller and outer torque limit remain fixed.
%
% Usage:
%
%   result = tune_outer_pd;
%
% Or select a wheel controller, voltage, and profile:
%
%   cfg = attitude_setup('LQI','attitude_step',12,'Fast');
%   result = tune_outer_pd(cfg);
%   % When result.BestConfig is populated:
%   replay = test_attitude_simple(result.BestConfig);
%
% The supplied configuration selects the inner motor and gains for every
% trial. The search changes only the outer Kp and Kd.
%
% Requirements:
%   MATLAB, Simulink, and Control System Toolbox.
%   Optimization Toolbox is not required.

%% 1. Load your existing configuration

if nargin < 1 || isempty(cfg)
    cfg = attitude_setup();
end

%% 2. TUNING SETTINGS
%
% Edit this section to change the tuning study.

% Desired rotation vector, degrees.
% [90;90;90] means 155.9 degrees about the [1;1;1] direction.
maneuver_deg = [90; 90; 90];

% Total simulation time, including time before the command.
simulationTime = 300;           % seconds

% Pointing tolerance and hold before spin-down.
angleTolerance_deg = 0.20;
holdTime_s = 2;

% Physics-check tolerances.
maxMomentumRelative = 1e-5;
maxQuaternionNormError = 1e-6;

% Search bounds for the shared outer PD gains.
KpBounds = [1e-6, 5e-4];
KdBounds = [1e-5, 5e-3];

% Tradeoff between speed and energy for feasible candidates.
timeWeight = 1;
energyWeight = 1;

% Number of trial points and local-search evaluations.
numberRandomCandidates = 20;
localMaxEvaluations = 24;

% Makes random trial points repeatable.
rng(20);

%% 3. Prepare the attitude maneuver

assert(isfile(cfg.modelFile), ...
    'Cannot find the Simulink model: %s', cfg.modelFile);

assert(norm(cfg.tauExternal) < 1e-15, ...
    ['This version assumes zero external torque for its momentum check. ' ...
     'Set cfg.tauExternal to zero before running.']);

assert(timeWeight >= 0 && energyWeight >= 0 && ...
       timeWeight + energyWeight > 0, ...
    'Set at least one objective weight greater than zero.');

cfg.AttitudeStopTime = simulationTime;
cfg.TargetRotation_deg = maneuver_deg;
cfg.metrics.AttitudeAbsBand_deg = angleTolerance_deg;
cfg.metrics.SettlingFraction = 0;
cfg.metrics.AttitudeHold_s = holdTime_s;

[cfg,P,Outer] = attitude_setup(cfg.ControllerName,'attitude_step',cfg);
motorController = cfg.ControllerName;
gainSource = 'Custom configuration';
if isfield(cfg.gainSource,motorController)
    gainSource = cfg.gainSource.(motorController);
end

load_system(cfg.modelFile);

%% 4. Read baseline gains

Kp0 = mean(diag(Outer.Kp));
Kd0 = mean(diag(Outer.Kd));

assert(norm(Outer.Kp-Kp0*eye(3),'fro') < 1e-12, ...
    'This tuner expects equal diagonal Kp values.');

assert(norm(Outer.Kd-Kd0*eye(3),'fro') < 1e-12, ...
    'This tuner expects equal diagonal Kd values.');

assert(Kp0 >= KpBounds(1) && Kp0 <= KpBounds(2), ...
    'Baseline Kp must lie inside KpBounds.');

assert(Kd0 >= KdBounds(1) && Kd0 <= KdBounds(2), ...
    'Baseline Kd must lie inside KdBounds.');

%% 5. Configure the Simulink run

baseInput = Simulink.SimulationInput(cfg.modelName);

baseInput = baseInput.setVariable('cfg',cfg);
baseInput = baseInput.setVariable('P',P);

baseInput = baseInput.setModelParameter( ...
    'StopTime', num2str(cfg.StopTime,16), ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode15s', ...
    'MaxStep', num2str(cfg.MaxStep,16), ...
    'RelTol', num2str(cfg.RelTol,16), ...
    'AbsTol', num2str(cfg.AbsTol,16), ...
    'SignalLogging', 'on', ...
    'SignalLoggingName', 'logsout', ...
    'DatasetSignalFormat', 'timeseries', ...
    'ReturnWorkspaceOutputs', 'on');

%% 6. Initialize results

history = struct( ...
    'Kp',{}, ...
    'Kd',{}, ...
    'SettlingTime_s',{}, ...
    'PointingSettled_s',{}, ...
    'ManeuverCompletion_s',{}, ...
    'FinalMaxWheelSpeed_rpm',{}, ...
    'FinalError_deg',{}, ...
    'FinalRate_deg_s',{}, ...
    'Energy_J',{}, ...
    'PeakWheelSpeed_rpm',{}, ...
    'PeakCurrent_A',{}, ...
    'MomentumRelative',{}, ...
    'QuaternionNormError',{}, ...
    'Feasible',{}, ...
    'Score',{});

fprintf('\n--- Outer PD tuning ---\n');
fprintf('Inner motor controller: %s, %s\n',motorController,cfg.motorName);
fprintf('Inner gains: %s\n',gainSource);
fprintf('Rotation vector: [%g %g %g] deg\n',maneuver_deg);
fprintf('Fixed torque limits: [%g %g %g] N*m\n',Outer.torqueMax);
fprintf('Energy window: %.2f to %.2f s\n', ...
    cfg.StepTime,cfg.StopTime);

%% 7. Run the baseline

fprintf('\nRunning baseline...\n');

baseline = simulateCandidate(Kp0,Kd0);

% Use baseline energy to normalize the energy objective.
energyScale = max(baseline.Energy_J,1e-9);

baseline.Score = scoreCandidate(baseline);
history(end+1) = baseline;

fprintf(['Baseline: Kp=%.4g | Kd=%.4g | pointing=%.3g s | complete=%.3g s | ' ...
         'energy=%.4g J | feasible=%d\n'], ...
    Kp0,Kd0,baseline.PointingSettled_s,baseline.ManeuverCompletion_s, ...
    baseline.Energy_J,baseline.Feasible);

%% 8. Try random candidates

for k = 1:numberRandomCandidates

    fprintf('\nRandom candidate %d of %d\n', ...
        k,numberRandomCandidates);

    evaluate(rand(1,2));

end

%% 9. Refine the best tested candidate

scores = [history.Score];
[~,bestIndex] = min(scores);

xStart = encodeGains( ...
    history(bestIndex).Kp, ...
    history(bestIndex).Kd);

options = optimset( ...
    'Display','iter', ...
    'MaxFunEvals',localMaxEvaluations, ...
    'MaxIter',localMaxEvaluations, ...
    'TolX',1e-3, ...
    'TolFun',1e-3);

fprintf('\nStarting local refinement...\n');

fminsearch(@evaluate,xStart,options);

%% 10. Select the best feasible candidate

candidateTable = struct2table(history);

result.Candidates = candidateTable;
result.Baseline = baseline;
result.MotorController = motorController;
result.MotorVoltage_V = cfg.Vmax;
result.MotorGainSource = gainSource;
result.InnerGains = cfg.gains.(motorController);
result.Maneuver_deg = maneuver_deg;
result.FixedTorqueMax = Outer.torqueMax;
result.Config = cfg;
result.BestConfig = [];

feasibleRows = find(candidateTable.Feasible);

if isempty(feasibleRows)

    result.Best = table();

    warning(['No tested candidate met the maneuver-completion and physics ' ...
             'requirements. Inspect result.Candidates; no best gain ' ...
             'set has been selected.']);

else

    [~,bestFeasible] = min(candidateTable.Score(feasibleRows));
    bestRow = feasibleRows(bestFeasible);

    result.Best = candidateTable(bestRow,:);

    fprintf('\nBest feasible candidate found:\n');
    disp(result.Best);

    result.BestConfig = cfg;
    result.BestConfig.Outer.Kp = result.Best.Kp*eye(3);
    result.BestConfig.Outer.Kd = result.Best.Kd*eye(3);
    result.BestConfig.controllersToTest = {motorController};
    result.BestConfig.AttitudeCases_deg = maneuver_deg.';
    fprintf('\nReplay this design with test_attitude_simple(result.BestConfig).\n');

end

fprintf('\nAll candidates: result.Candidates\n');

%% ========================================================================
% Evaluate one point in the search
% ========================================================================

    function score = evaluate(x)

        % fminsearch is unconstrained; reject values outside our bounds.
        if any(~isfinite(x)) || any(x < 0) || any(x > 1)
            score = 3 + sum((x-0.5).^2);
            return;
        end

        [Kp,Kd] = decodeGains(x);

        % Reuse an existing result if the point has already been tested.
        if ~isempty(history)

            oldKp = [history.Kp];
            oldKd = [history.Kd];

            match = find( ...
                abs(log(oldKp/Kp)) < 1e-10 & ...
                abs(log(oldKd/Kd)) < 1e-10,1);

            if ~isempty(match)
                score = history(match).Score;
                return;
            end

        end

        candidate = simulateCandidate(Kp,Kd);
        candidate.Score = scoreCandidate(candidate);

        history(end+1) = candidate;
        score = candidate.Score;

        fprintf(['Kp=%.4g | Kd=%.4g | pointing=%.3g s | complete=%.3g s | ' ...
                 'energy=%.4g J | peak wheel=%.0f rpm | ' ...
                 'final rate=%.4g deg/s | feasible=%d\n'], ...
            Kp,Kd,candidate.PointingSettled_s,candidate.ManeuverCompletion_s,candidate.Energy_J, ...
            candidate.PeakWheelSpeed_rpm,candidate.FinalRate_deg_s, ...
            candidate.Feasible);

    end

%% ========================================================================
% Simulate one set of outer gains
% ========================================================================

    function candidate = simulateCandidate(Kp,Kd)

        trialOuter = Outer;

        trialOuter.Kp = Kp*eye(3);
        trialOuter.Kd = Kd*eye(3);

        trialCfg = cfg;
        trialCfg.Outer = trialOuter;

        input = baseInput;
        input = input.setVariable('cfg',trialCfg);
        input = input.setVariable('Outer',trialOuter);

        % Let simulation and logging errors stop the search.
        out = sim(input);

        assert(any(strcmp(who(out),'logsout')), ...
            'Missing logsout. Enable signal logging.');

        logs = out.logsout;

        [t,q] = readVector(logs,'q',4);
        [tRef,qRef] = readVector(logs,'q_ref',4);
        [tRate,rate] = readVector(logs,'body_rate',3);
        [tWheel,wheel] = readVector(logs,'wheel_speed',4);
        [tCurrent,current] = readVector(logs,'current',4);
        [tEnergy,energy] = readVector(logs,'energy_drawn',4);

        assert(t(1) <= cfg.StepTime && ...
               t(end) >= cfg.StopTime-1e-9, ...
            'The quaternion log does not cover the complete test window.');

        % Compare all quantities on the quaternion time vector.
        qRef = interp1(tRef,qRef,t,'previous');
        rate = interp1(tRate,rate,t,'linear');
        wheel = interp1(tWheel,wheel,t,'linear');
        current = interp1(tCurrent,current,t,'linear');

        energyStart = interp1( ...
            tEnergy,energy,cfg.StepTime,'linear');

        energyEnd = interp1( ...
            tEnergy,energy,cfg.StopTime,'linear');

        assert(all(isfinite([qRef(:);rate(:);wheel(:);current(:); ...
                             energyStart(:);energyEnd(:)])), ...
            'A logged signal does not cover the complete test window.');

        %% Calculate attitude error

        qLength = vecnorm(q,2,2);
        qRefLength = vecnorm(qRef,2,2);

        assert(all(qLength > 0) && all(qRefLength > 0), ...
            'Quaternion signals must not contain zero vectors.');

        qUnit = q ./ qLength;
        qRefUnit = qRef ./ qRefLength;

        % q and -q describe the same attitude.
        qDot = abs(sum(qUnit.*qRefUnit,2));
        qDot = min(max(qDot,0),1);

        error_deg = 2*acos(qDot)*180/pi;

        after = t >= cfg.StepTime;
        timeAfter = t(after)-cfg.StepTime;

        % Keep the original angle-only field for comparing earlier studies.
        settling = settlingTime(timeAfter,error_deg(after)<=angleTolerance_deg,holdTime_s);

        %% Calculate reported quantities

        rate_deg_s = vecnorm(rate,2,2)*180/pi;
        spinDownTime = attitude_spin_down_time(logs);
        [pointing,completion,finalWheel] = attitude_maneuver_metrics( ...
            t,error_deg,rate_deg_s,wheel,spinDownTime,cfg);

        energyDrawn = sum(energyEnd-energyStart);

        assert(isfinite(energyDrawn) && energyDrawn >= -1e-8, ...
            'The drawn-energy log is invalid.');

        energyDrawn = max(energyDrawn,0);

        peakWheel_rpm = ...
            max(abs(wheel(after,:)),[],'all')*60/(2*pi);

        peakCurrent_A = ...
            max(abs(current(after,:)),[],'all');

        %% Check angular momentum in inertial coordinates

        hWheel = wheel .* P.Jwheel.';

        Hbody = ...
            (P.J_locked*rate.').' + ...
            (P.G*hWheel.').';

        HInertial = rotateBodyToInertial(qUnit,Hbody);

        residual = HInertial-HInertial(1,:);

        momentumScale = max([ ...
            1e-12; ...
            vecnorm(Hbody,2,2); ...
            vecnorm((P.J_locked*rate.').',2,2); ...
            vecnorm((P.G*hWheel.').',2,2)]);

        relativeMomentumError = ...
            max(vecnorm(residual,2,2))/momentumScale;

        quaternionError = max(abs(qLength-1));

        %% Candidate feasibility

        feasible = ...
            isfinite(completion) && ...
            relativeMomentumError <= maxMomentumRelative && ...
            quaternionError <= maxQuaternionNormError;

        candidate = struct( ...
            'Kp',Kp, ...
            'Kd',Kd, ...
            'SettlingTime_s',settling, ...
            'PointingSettled_s',pointing, ...
            'ManeuverCompletion_s',completion, ...
            'FinalMaxWheelSpeed_rpm',finalWheel, ...
            'FinalError_deg',error_deg(end), ...
            'FinalRate_deg_s',rate_deg_s(end), ...
            'Energy_J',energyDrawn, ...
            'PeakWheelSpeed_rpm',peakWheel_rpm, ...
            'PeakCurrent_A',peakCurrent_A, ...
            'MomentumRelative',relativeMomentumError, ...
            'QuaternionNormError',quaternionError, ...
            'Feasible',feasible, ...
            'Score',NaN);

    end

%% ========================================================================
% Score each candidate
% ========================================================================

    function score = scoreCandidate(candidate)

        if candidate.Feasible

            availableTime = cfg.StopTime-cfg.StepTime;

            rawScore = ...
                timeWeight*(candidate.ManeuverCompletion_s/availableTime) + ...
                energyWeight*(candidate.Energy_J/energyScale);

            % Map all feasible scores to [0,1).
            % This preserves their ordering and keeps them below
            % every infeasible score.
            score = (2/pi)*atan(rawScore);

        else

            % Infeasible scores are greater than 1. Guide the search
            % toward meeting each of the completion conditions.
            bandRatios = [candidate.FinalError_deg/angleTolerance_deg, ...
                candidate.FinalRate_deg_s/cfg.metrics.BodyRateBand_deg_s, ...
                candidate.FinalMaxWheelSpeed_rpm/cfg.spinDown.WheelSpeedBand_rpm];
            completionPenalty = sum(max(bandRatios-1,0));

            physicsPenalty = ...
                double(candidate.MomentumRelative > maxMomentumRelative) + ...
                double(candidate.QuaternionNormError > maxQuaternionNormError);

            score = 1 ...
                + (2/pi)*atan(1 + completionPenalty + physicsPenalty);

        end

    end

%% ========================================================================
% Convert gains to and from normalized log-space search variables
% ========================================================================

    function x = encodeGains(Kp,Kd)

        lower = log10([KpBounds(1),KdBounds(1)]);
        upper = log10([KpBounds(2),KdBounds(2)]);

        x = (log10([Kp,Kd])-lower)./(upper-lower);

    end

    function [Kp,Kd] = decodeGains(x)

        lower = log10([KpBounds(1),KdBounds(1)]);
        upper = log10([KpBounds(2),KdBounds(2)]);

        gains = 10.^(lower+x.*(upper-lower));

        Kp = gains(1);
        Kd = gains(2);

    end

end


%% ========================================================================
% Read one logged vector
% ========================================================================

function [t,y] = readVector(logs,name,width)

assert(any(strcmp(logs.getElementNames,name)), ...
    'Missing logged signal: %s',name);

signal = logs.getElement(name).Values;

assert(isa(signal,'timeseries'), ...
    '%s must be logged as a numeric timeseries.',name);

t = double(signal.Time(:));
y = double(signal.Data);

if ~signal.IsTimeFirst
    n = ndims(y);
    y = permute(y,[n,1:n-1]);
end

assert(numel(t) >= 2 && size(y,1) == numel(t), ...
    'Cannot identify the time dimension for %s.',name);

y = reshape(y,numel(t),[]);

assert(size(y,2) == width, ...
    '%s must contain %d elements.',name,width);

assert(all(isfinite(t)) && all(isfinite(y(:))), ...
    '%s contains nonfinite values.',name);

[t,keep] = unique(t,'last');
y = y(keep,:);

end


%% ========================================================================
% Calculate attitude-only settling time
% ========================================================================

function value = settlingTime(t,inside,holdTime)

value = NaN;

lastOutside = find(~inside,1,'last');

if isempty(lastOutside)

    candidate = t(1);

elseif lastOutside < numel(t)

    candidate = t(lastOutside+1);

else

    return;

end

% The signal must remain inside for the rest of the logged run,
% with at least holdTime remaining.
if t(end)-candidate >= holdTime
    value = candidate;
end

end


%% ========================================================================
% Rotate body-frame vectors into inertial coordinates
% ========================================================================

function vInertial = rotateBodyToInertial(q,vBody)

qVector = q(:,2:4);
qScalar = q(:,1);

vInertial = vBody + ...
    2*cross(qVector, ...
        cross(qVector,vBody,2) + qScalar.*vBody,2);

end