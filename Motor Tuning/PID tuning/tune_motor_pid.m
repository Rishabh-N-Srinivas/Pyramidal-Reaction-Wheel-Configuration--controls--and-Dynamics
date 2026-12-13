%% Tune the PID speed controller for the 6 V and 12 V motors
% The search starts with PI and filtered PID designs from each motor model.
% A bounded search evaluates those designs with voltage saturation and
% anti-windup enabled in PID_tuning.slx. It then refines the best designs
% for the Energy, Balanced, and Fast profiles.
% Results stay in pidResults until you call savePIDTuning().

clear; clc;
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(projectFolder);
motor_setup;

%% Test conditions and search settings
cfg.stepTime = 1;
cfg.horizon = 3;
cfg.tailWindow = 0.5;
cfg.holdTime = 0.25;
cfg.target = 3000*2*pi/60;
cfg.maxOvershoot = 1;         % Percent of target
cfg.maxTailError = 0.1;       % Percent of target over the final 0.5 s
cfg.maxRise = 0.10;
cfg.maxSettling = 0.30;

cfg.bandwidths = [10 30 80 160]; % Target crossover frequencies, rad/s
cfg.phaseMargin = 70;            % Target phase margin for the linear designs, deg
cfg.nRandom = 18;
cfg.maxEvaluations = 45;         % Local-search evaluations per profile
cfg.randomSeed = 7;
cfg.selectedProfile = 2;
cfg.profileNames = ["Energy","Balanced","Fast"];
cfg.gainNames = {'Kp','Ki','Kd','N','b','Kaw'};
cfg.weights = [0.4 0.5 5.0 2.0 1.0 1.0; ...
               1.0 2.0 2.0 1.0 2.0 2.0; ...
               3.0 4.0 0.5 0.2 2.0 2.0];
% Gain order is [Kp Ki Kd N b Kaw]. The offset lets Kd be exactly zero
% for a PI seed while allocating more search resolution to small gains.
cfg.lower = [1e-4 1e-4 0    20   0 0.1];
cfg.upper = [0.30 10   1e-3 2000 1 1000];
cfg.gainOffset = [0 0 1e-9 0 0 0];
cfg.logColumns = [1 2 3 4 6];

%% Run each motor against the same command with its own plant and voltage limit
modelFile = fullfile(tuningFolder,'PID_tuning.slx');
assert(isfile(modelFile),'Could not find %s.',modelFile);
[~,model] = fileparts(modelFile);
load_system(modelFile);
maxStep = str2double(get_param(model,'MaxStep'));
assert(isfinite(maxStep) && maxStep > 0 && maxStep <= 1e-4, ...
    'Set the saved model maximum solver step to 1e-4 s, then rerun.');

pidResults(1) = tuneMotor(motor_6v,model,cfg);
pidResults(2) = tuneMotor(motor_12v,model,cfg);
savePIDTuning = @() writeTuningFiles(tuningFolder,pidResults);
fprintf('\nCall savePIDTuning() to save both workbooks.\n');

for motorIndex = 1:numel(pidResults)
    plotComparison(pidResults(motorIndex),cfg.target);
end

%% Tune one motor and collect its settings, selected profiles, and trial history
function result = tuneMotor(motor,model,cfg)
    cfg.Vmax = motor.max_voltage;
    cfg.Vmin = -cfg.Vmax;
    plant = motor.omega_tf;
    feedforward = 1/dcgain(plant);
    holdVoltage = feedforward*cfg.target;
    assert(isfinite(holdVoltage) && holdVoltage > 0 && holdVoltage < cfg.Vmax, ...
        'The %.0f rpm target is outside the modeled steady-state range of %s.', ...
        cfg.target*60/(2*pi),motor.name);
    holdCurrent = dcgain(motor.current_tf)*holdVoltage;
    spinEnergy = 0.5*motor.inertia_total*cfg.target^2;
    cfg.energyScale = spinEnergy + cfg.horizon*holdVoltage*holdCurrent;
    cfg.powerScale = cfg.Vmax^2/motor.resistance;

    input = Simulink.SimulationInput(model);
    input = input.setVariable('target_tf',plant);
    input = input.setVariable('current_tf',motor.current_tf);
    input = input.setVariable('Target_speed',cfg.target);
    input = input.setVariable('Vmax',cfg.Vmax);
    input = input.setVariable('Vmin',cfg.Vmin);
    input = input.setVariable('Ff',feedforward);
    input = input.setModelParameter('StopTime',num2str(cfg.stepTime+cfg.horizon,16));

    fprintf('\nTuning %s at %.0f rpm\n',motor.name,cfg.target*60/(2*pi));
    [seeds,sources] = linearDesigns(plant,holdVoltage,cfg);
    [selected,history] = searchGains(seeds,sources,input,cfg);
    comparison = [table(cfg.profileNames(:),'VariableNames',{'Profile'}),history(selected,:)];
    disp(comparison(:,{'Profile','RiseTime_s','SettlingTime_s','Overshoot_pct', ...
        'EnergyDrawn_J','PeakCurrent_A','MeetsGoals'}));
    if ~comparison.MeetsGoals(cfg.selectedProfile)
        warning('The selected %s profile for %s missed at least one goal.', ...
            cfg.profileNames(cfg.selectedProfile),motor.name);
    end

    responses = cell(height(comparison),1);
    for k = 1:height(comparison)
        [~,responses{k}] = simulateGains(table2array(comparison(k,cfg.gainNames)),input,cfg);
    end
    selectedGains = table2struct(comparison(cfg.selectedProfile,cfg.gainNames));
    selectedGains.Ff = feedforward;
    selectedGains.Target_speed = cfg.target;
    selectedGains.Vmax = cfg.Vmax;
    selectedGains.Vmin = cfg.Vmin;
    selectedGains.motorName = string(motor.name);

    result.Motor = string(motor.name);
    result.Gains = selectedGains;
    result.Comparison = comparison;
    result.History = history;
    result.Responses = responses;
    result.Settings = settingsTable(motor,cfg,holdVoltage);
    result.Weights = [table(cfg.profileNames(:),'VariableNames',{'Profile'}), ...
        array2table(cfg.weights,'VariableNames',{'RiseTime','SettlingTime', ...
        'DrawnEnergy','PeakDrawnPower','Overshoot','SteadyStateError'})];
end

%% Generate candidates from the linear motor model
function [seeds,sources] = linearDesigns(plant,holdVoltage,cfg)
    options = pidtuneOptions('PhaseMargin',cfg.phaseMargin,'DesignFocus','reference-tracking');
    seeds = zeros(0,numel(cfg.gainNames));
    sources = strings(0,1);
    for bandwidth = cfg.bandwidths
        for kind = ["PI","PIDF"]
            [controller,info] = pidtune(plant,char(kind),bandwidth,options);
            if ~info.Stable
                continue
            end
            filterRate = 50;
            if controller.Tf > 0
                filterRate = 1/controller.Tf;
            end
            trackingRate = controller.Ki/max(controller.Kp,cfg.lower(1));
            gains = [controller.Kp controller.Ki controller.Kd filterRate 1 trackingRate];
            gains = min(max(gains,cfg.lower),cfg.upper);

            % A smaller setpoint weight leaves voltage headroom at the step.
            weightedGains = gains;
            weightedGains(5) = min(1,max(0,(0.85*cfg.Vmax-holdVoltage)/(gains(1)*cfg.target)));
            seeds = [seeds;gains;weightedGains]; %#ok<AGROW>
            label = sprintf('%s at %g rad/s',kind,bandwidth);
            sources = [sources;string(label);string(label) + " with setpoint weighting"]; %#ok<AGROW>
        end
    end
    assert(~isempty(seeds),'pidtune did not return a stable PI or PIDF design.');
end

%% Search the saturated Simulink model and retain the best result per profile
function [selected,history] = searchGains(seeds,seedSources,baseInput,cfg)
    X = zeros(0,numel(cfg.gainNames));
    P = X;
    metrics = repmat(failedMetrics(),0,1);
    sources = strings(0,1);
    failures = strings(0,1);
    stream = RandStream('mt19937ar','Seed',cfg.randomSeed);

    for k = 1:size(seeds,1)
        evaluate(gainCoordinates(seeds(k,:),cfg),1,seedSources(k));
    end
    if all(strlength(failures) > 0)
        error('All linear designs failed in Simulink. First error: %s',failures(1));
    end
    for k = 1:cfg.nRandom
        evaluate(rand(stream,1,numel(cfg.gainNames)),1,"Random search");
    end

    options = optimset('Display','off','MaxFunEvals',cfg.maxEvaluations, ...
        'MaxIter',cfg.maxEvaluations,'TolX',1e-3,'TolFun',1e-3);
    for profile = 1:numel(cfg.profileNames)
        [~,best] = min(arrayfun(@(m) designScore(m,cfg,profile),metrics));
        fprintf('Refining %s profile...\n',cfg.profileNames(profile));
        % Put the initial simplex inside the bounds even when a seed is on an edge.
        start = min(max(X(best,:),0.02),0.94);
        label = cfg.profileNames(profile) + " refinement";
        fminsearch(@(x) evaluate(x,profile,label),start,options);
    end

    selected = zeros(numel(cfg.profileNames),1);
    for profile = 1:numel(cfg.profileNames)
        [~,selected(profile)] = min(arrayfun(@(m) designScore(m,cfg,profile),metrics));
    end
    history = [table((1:size(P,1))',sources,'VariableNames',{'Trial','Source'}), ...
        array2table(P,'VariableNames',cfg.gainNames),struct2table(metrics), ...
        table(failures,'VariableNames',{'SimulationError'})];

    function score = evaluate(x,profile,source)
        if any(~isfinite(x))
            score = 1e12;
            return
        end
        if any(x < 0) || any(x > 1)
            score = 100 + sum((x-min(max(x,0),1)).^2);
            return
        end
        match = find(max(abs(X-x),[],2) < 1e-12,1);
        if ~isempty(match)
            score = designScore(metrics(match),cfg,profile);
            return
        end
        p = gainsFromCoordinates(x,cfg);
        failure = "";
        try
            m = simulateGains(p,baseInput,cfg);
        catch err
            if strcmp(err.identifier,'MATLAB:OperationTerminated'), rethrow(err); end
            m = failedMetrics();
            failure = string(err.message);
        end
        X(end+1,:) = x;
        P(end+1,:) = p;
        metrics(end+1,1) = m;
        sources(end+1,1) = source;
        failures(end+1,1) = failure;
        score = designScore(m,cfg,profile);
        if mod(size(P,1),20) == 0
            fprintf('  %d candidates tested\n',size(P,1));
        end
    end
end

function m = failedMetrics()
    m = struct('RiseTime_s',Inf,'SettlingTime_s',Inf,'Overshoot_pct',Inf, ...
        'SSE_pct',Inf,'TailMaxError_pct',Inf,'EnergyDrawn_J',Inf, ...
        'NetEnergy_J',Inf,'AverageDrawnPower_W',Inf,'PeakPower_W',Inf, ...
        'PeakCurrent_A',Inf,'EnergyToSettle_J',NaN,'MeetsGoals',false);
end

function score = designScore(m,cfg,profile)
    if ~isfinite(m.EnergyDrawn_J)
        score = 1e12;
        return
    end
    rise = m.RiseTime_s;
    settling = m.SettlingTime_s;
    if ~isfinite(rise), rise = 10*cfg.horizon; end
    if ~isfinite(settling), settling = 10*cfg.horizon; end
    terms = [rise/cfg.maxRise,settling/cfg.maxSettling,m.EnergyDrawn_J/cfg.energyScale, ...
        m.PeakPower_W/cfg.powerScale,m.Overshoot_pct/cfg.maxOvershoot, ...
        m.SSE_pct/cfg.maxTailError];
    cost = sum(cfg.weights(profile,:).*terms);
    if m.MeetsGoals
        score = normalizedCost(cost);
        return
    end
    violations = max([terms([1 2 5]),m.TailMaxError_pct/cfg.maxTailError, ...
        settling/(cfg.horizon-cfg.holdTime)]-1,0);
    score = 1 + normalizedCost(sum(violations.^2) + 0.01*normalizedCost(cost));
end

function y = normalizedCost(x)
    y = (2/pi)*atan(x);
end

function x = gainCoordinates(p,cfg)
    lower = searchScale(cfg.lower,cfg);
    upper = searchScale(cfg.upper,cfg);
    x = min(max((searchScale(p,cfg)-lower)./(upper-lower),0),1);
end

function p = gainsFromCoordinates(x,cfg)
    lower = searchScale(cfg.lower,cfg);
    upper = searchScale(cfg.upper,cfg);
    p = lower+x.*(upper-lower);
    cols = cfg.logColumns;
    p(cols) = 10.^p(cols)-cfg.gainOffset(cols);
    p = min(max(p,cfg.lower),cfg.upper);
end

function p = searchScale(p,cfg)
    cols = cfg.logColumns;
    p(cols) = log10(p(cols)+cfg.gainOffset(cols));
end

%% Simulate one candidate using the saved PID model
function [m,r] = simulateGains(p,baseInput,cfg)
    input = baseInput;
    for j = 1:numel(cfg.gainNames)
        input = input.setVariable(cfg.gainNames{j},p(j));
    end
    out = sim(input);
    assert(any(strcmp(who(out),'logsout')), ...
        'Missing logsout: enable model signal logging and mark the three wires.');
    [tw,w] = signalData(out.logsout,'omega');
    [tv,v] = signalData(out.logsout,'voltage');
    [ti,i] = signalData(out.logsout,'current');
    endTime = cfg.stepTime + cfg.horizon;
    assert(min([tw(end),tv(end),ti(end)]) >= endTime-1e-9, ...
        'Saved Stop time must be at least %.4g s, with full histories logged.',endTime);
    assert(max([tw(1),tv(1),ti(1)]) <= cfg.stepTime, ...
        'Logging must include the step at t=1 s. Disable data-point limits.');
    before = tw < cfg.stepTime-1e-6;
    assert(~any(abs(w(before)) > 0.01*cfg.target), ...
        'Motor moves before t=1 s. Check step time, initial conditions, and target.');
    % Merge adaptive sample times so electrical transients are retained.
    t = unique([cfg.stepTime;tw;tv;ti;endTime;endTime-cfg.tailWindow]);
    t = t(t >= cfg.stepTime & t <= endTime);
    omega = interp1(tw,w,t,'linear','extrap');
    voltage = interp1(tv,v,t,'linear','extrap');
    current = interp1(ti,i,t,'linear','extrap');
    assert(max(abs(voltage)) <= cfg.Vmax+1e-6,'Applied voltage exceeded the motor limit.');
    t = t-cfg.stepTime; % Critical: remove the one-second command delay.
    power = voltage.*current;
    drawnPower = max(power,0);
    err = cfg.target-omega;
    S = stepinfo(omega,t,cfg.target,0,'SettlingTimeThreshold',0.02);
    m = failedMetrics();
    m.RiseTime_s = S.RiseTime;
    outside = find(abs(err) > 0.02*cfg.target,1,'last');
    if isempty(outside), settling = 0;
    elseif outside == numel(t), settling = Inf;
    else, settling = t(outside+1);
    end
    m.SettlingTime_s = settling;
    m.Overshoot_pct = 100*max(0,max(omega)-cfg.target)/cfg.target;
    tail = t >= cfg.horizon-cfg.tailWindow;
    meanError = trapz(t(tail),err(tail))/cfg.tailWindow;
    m.SSE_pct = 100*abs(meanError)/cfg.target; % Finite-window bias estimate.
    m.TailMaxError_pct = 100*max(abs(err(tail)))/cfg.target;
    m.EnergyDrawn_J = trapz(t,drawnPower); % SAME horizon for every controller.
    m.NetEnergy_J = trapz(t,power);       % Reports returned energy separately.
    m.AverageDrawnPower_W = m.EnergyDrawn_J/cfg.horizon;
    m.PeakPower_W = max(drawnPower);
    m.PeakCurrent_A = max(abs(current));
    m.EnergyToSettle_J = NaN;
    if isfinite(settling)
        cumulativeEnergy = cumtrapz(t,drawnPower);
        m.EnergyToSettle_J = interp1(t,cumulativeEnergy,settling);
    end
    m.MeetsGoals = isfinite(m.RiseTime_s) && isfinite(settling) && ...
        m.RiseTime_s <= cfg.maxRise && settling <= cfg.maxSettling && ...
        settling <= cfg.horizon-cfg.holdTime && ...
        m.Overshoot_pct <= cfg.maxOvershoot && ...
        m.TailMaxError_pct <= cfg.maxTailError;
    r = struct('t',t,'omega',omega,'voltage',voltage,'current',current,'power',power);
end

function [t,y] = signalData(logs,name)
    signalNames = getElementNames(logs);
    assert(any(strcmp(signalNames,name)), ...
        'Missing signal "%s". Name and log that wire in Simulink.',name);
    ts = logs.get(name).Values;
    t = double(ts.Time(:)); y = double(squeeze(ts.Data)); y = y(:);
    assert(numel(t) == numel(y) && numel(t) > 1 && ...
        all(isfinite(t)) && all(isfinite(y)), ...
        'Signal "%s" must contain finite scalar samples.',name);
    [t,keep] = unique(t,'last'); y = y(keep);
end

%% Report setup and manual workbook export
function settings = settingsTable(motor,cfg,holdVoltage)
    settings = table(string(motor.name),cfg.Vmax,cfg.target*60/(2*pi), ...
        holdVoltage,cfg.stepTime,cfg.horizon,cfg.tailWindow,cfg.holdTime, ...
        cfg.maxRise,cfg.maxSettling,cfg.maxOvershoot,cfg.maxTailError, ...
        cfg.energyScale,cfg.powerScale,string(strtrim(sprintf('%g ',cfg.bandwidths))), ...
        cfg.phaseMargin,cfg.nRandom,cfg.randomSeed,cfg.maxEvaluations, ...
        cfg.profileNames(cfg.selectedProfile),'VariableNames',{'Motor', ...
        'SupplyLimit_V','TargetSpeed_rpm','NominalHoldVoltage_V','StepTime_s', ...
        'EnergyWindow_s','TailWindow_s','SettlingHold_s','MaxRiseTime_s', ...
        'MaxSettlingTime_s','MaxOvershoot_pct','MaxTailError_pct','EnergyScale_J', ...
        'PeakPowerScale_W','SeedBandwidths_rad_s','SeedPhaseMargin_deg', ...
        'RandomTrials','RandomSeed','RefinementBudgetPerProfile','SelectedProfile'});
end

function writeTuningFiles(folder,results)
    for k = 1:numel(results)
        result = results(k);
        file = fullfile(folder,sprintf('PID tuning results - %gv.xlsx',result.Gains.Vmax));
        writetable(excelValues(result.Comparison),file,'Sheet','Comparison','WriteMode','replacefile');
        writetable(excelValues(result.History),file,'Sheet','All Trials');
        writetable(result.Settings,file,'Sheet','Motor and Goals');
        writetable(result.Weights,file,'Sheet','Profile Weights');
        fprintf('Saved %s\n',file);
    end
end

function T = excelValues(T)
    for column = 1:width(T)
        name = T.Properties.VariableNames{column};
        values = T.(name);
        if isnumeric(values) && any(~isfinite(values(:)))
            cells = num2cell(values);
            cells(isnan(values)) = {'Unavailable'};
            cells(isinf(values) & values > 0) = {'Not reached'};
            cells(isinf(values) & values < 0) = {'-Inf'};
            T.(name) = cells;
        end
    end
end

function plotComparison(result,target)
    figure('Name',result.Motor + " PID tuning");
    tiledlayout(3,1);
    signals = {'omega','power','current'};
    units = {'Speed (rad/s)','Terminal power (W)','Current (A)'};
    for panel = 1:numel(signals)
        nexttile; hold on; grid on;
        for k = 1:numel(result.Responses)
            r = result.Responses{k};
            plot(r.t,r.(signals{panel}),'LineWidth',1.3, ...
                'DisplayName',result.Comparison.Profile(k));
        end
        ylabel(units{panel});
        if panel == 1
            yline(target,'k--','Target','HandleVisibility','off');
            legend('Location','best');
        end
        if panel == numel(signals)
            xlabel('Time after step (s)');
        end
    end
end
