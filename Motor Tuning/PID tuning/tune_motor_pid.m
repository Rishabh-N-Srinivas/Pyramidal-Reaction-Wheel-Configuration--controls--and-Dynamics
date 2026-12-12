%% Tune your hand-built PID using simulations of YOUR corrected model.
% Save this script beside PID_tuning.slx in "Motor Tuning".
% motor_setup.m and Motor.m should be in the parent folder or on the path.
% Requires MATLAB, Simulink, and Control System Toolbox. No optimization
% toolbox is required. This is a finite local search, not a global optimum.
%
% METHOD: pidtune starting points + random exploration + fminsearch on the
% actual saturated model. Three choices expose the speed/energy tradeoff.
% Energy in the objective = integral(max(V*I,0)) over a fixed 3-second window.
% This does not assume regenerated energy is recoverable by your electronics.
% No motor-driver losses, current limit, thermal model, or sensor noise added.
%
% REFERENCES:
% https://www.mathworks.com/help/control/ref/dynamicsystem.pidtune.html
% https://www.mathworks.com/help/control/ref/pidtuneoptions.html
% https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html
% https://www.mathworks.com/help/simulink/slref/simulink.simulationinput.setvariable.html
% https://www.mathworks.com/help/matlab/ref/fminsearch.html
% https://www.mathworks.com/help/control/ref/dynamicsystem.stepinfo.html

clear; clc;
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(projectFolder);
motor_setup;

%% 1. Target, voltage limits, and current gains for a fair baseline
Target_speed = 3000*2*pi/60; % rad/s
Vmax = motor_6v.max_voltage;
assert(isscalar(Vmax) && isfinite(Vmax) && Vmax > 0, ...
    'motor_setup must supply the motor maximum voltage.');
Vmin = -Vmax;
target_tf = motor_6v.omega_tf;
current_tf = motor_6v.current_tf;
Ff = 1/dcgain(target_tf); % Keep nominal steady-state feedforward fixed.

% Replace this row with your CURRENT gains if you have changed them.
%                 Kp                  Ki                  Kd    N  b
baseline = [0.0587165113301753, 0.690049616376196, 1.47554594650596e-7, 50, 1, ...
    0.690049616376196/0.0587165113301753]; % Final entry = Kaw.

%% 2. Design goals: edit these numbers to express what "good" means
cfg.stepTime = 1;             % Must match the Step block.
cfg.horizon = 3;              % Compare ALL candidates from t=1 to t=4.
cfg.tailWindow = 0.5;         % Last 0.5 s estimates steady-state behavior.
cfg.holdTime = 0.25;          % Must remain settled for at least this long.
cfg.target = Target_speed;
cfg.maxOvershoot = 1;         % Percent of target (design goal, not a guarantee).
cfg.maxTailError = 0.1;       % Worst absolute error in final window, percent.
cfg.maxRise = 0.10;           % s, 10-90% rise-time goal.
cfg.maxSettling = 0.30;       % s AFTER the step, with a +/-2% band.
cfg.nRandom = 24;            % Increase for wider exploration.
cfg.maxEvaluations = 100;    % Per profile; total roughly 340 simulations.
cfg.selectedProfile = 2;     % 1 = Energy, 2 = Balanced, 3 = Fast.
cfg.profileNames = ["Energy", "Balanced", "Fast"];
% Columns: rise time, settling time, fixed-window energy, peak drawn power,
%          overshoot, estimated steady-state error. All are normalized.
cfg.weights = [0.4 0.5 5.0 2.0 1.0 1.0; ...
               1.0 2.0 2.0 1.0 2.0 2.0; ...
               3.0 4.0 0.5 0.2 2.0 2.0];

% Search bounds: [Kp Ki Kd N b Kaw]. Positive gains use logarithmic scaling.
cfg.lower = [1e-4, 1e-4, 1e-10, 20,   0, 0.1];
cfg.upper = [0.30, 10,   1e-3,  2000, 1, 1000];
cfg.logColumns = [1 2 3 4 6];
rng(7); % Repeatable search starting points.

%% 3. Load the corrected model; keep its saved wiring and solver settings
modelFile = fullfile(tuningFolder,'PID_tuning.slx');
if ~isfile(modelFile)
    [file,folder] = uigetfile('*.slx','Select your corrected PID_tuning model');
    assert(~isequal(file,0),'No model selected.');
    modelFile = fullfile(folder,file);
end
[~,model] = fileparts(modelFile);
load_system(modelFile);
maxStep = str2double(get_param(model,'MaxStep'));
assert(isfinite(maxStep) && maxStep <= 1e-4 && maxStep > 0, ...
    'Set the saved model maximum solver step to 1e-4 s, then rerun.');

% SimulationInput changes VARIABLE VALUES for each trial. It does not
% reconnect wires or replace the settings inside your blocks.
baseInput = Simulink.SimulationInput(model);
variables = {'motor_6v','target_tf','current_tf','Target_speed','Vmax','Vmin','Ff'};
values = {motor_6v,target_tf,current_tf,Target_speed,Vmax,Vmin,Ff};
for k = 1:numel(variables)
    baseInput = baseInput.setVariable(variables{k},values{k});
end

%% 4. Measure the baseline and generate starting gains
fprintf('\nMeasuring current gains in the saved model...\n');
[baselineMetrics,~] = simulateGains(baseline,baseInput,cfg);
cfg.energyScale = max(baselineMetrics.EnergyDrawn_J,1e-9);
cfg.powerScale = max(baselineMetrics.PeakPower_W,1e-9);
disp(struct2table(baselineMetrics));
fprintf('Settling times above are measured AFTER the step at t=1 s.\n');

seeds = baseline;
options = pidtuneOptions('PhaseMargin',70,'DesignFocus','reference-tracking');
for bandwidth = [10 30 80 160] % Linear designs are STARTING POINTS only.
    for kind = ["PI" "PIDF"]
        C = pidtune(target_tf,char(kind),bandwidth,options);
        filterN = 50;
        if C.Tf > 0, filterN = 1/C.Tf; end
        p = [C.Kp,C.Ki,max(C.Kd,1e-10),filterN,1,C.Ki/max(C.Kp,1e-9)];
        seeds(end+1,:) = min(max(p,cfg.lower),cfg.upper); %#ok<SAGROW>
    end
end

%% 5. Search using your actual Simulink responses
[gains,searchHistory] = searchGains(seeds,baselineMetrics,baseInput,cfg);

%% 6. Compare the baseline and the three selected choices
labels = ["Baseline",cfg.profileNames];
allGains = [baseline;gains];
records = repmat(baselineMetrics,4,1);
responses = cell(4,1);
for k = 1:4
    [records(k),responses{k}] = simulateGains(allGains(k,:),baseInput,cfg);
end
comparison = [table(labels','VariableNames',{'Choice'}), ...
    array2table(allGains,'VariableNames',{'Kp','Ki','Kd','N','b','Kaw'}), ...
    struct2table(records)];
disp(comparison);
if ~any(comparison.MeetsGoals(2:end))
    warning(['No tested candidate met every goal. Inspect the table and ' ...
        'increase the search budget or revise the goals; do not assume success.']);
end

%% 7. Leave the chosen gains in the workspace for your normal metrics script
p = gains(cfg.selectedProfile,:);
Kp = p(1); Ki = p(2); Kd = p(3); N = p(4); b = p(5); Kaw = p(6);
fprintf('\nSelected profile: %s\n',cfg.profileNames(cfg.selectedProfile));
fprintf('Kp=%.12g; Ki=%.12g; Kd=%.12g; N=%.12g; b=%.12g; Kaw=%.12g;\n',p);
fprintf('Ff=%.12g; Vmax=%.12g; Vmin=%.12g; Target_speed=%.12g;\n', ...
    Ff,Vmax,Vmin,Target_speed);
gainData = struct('Kp',Kp,'Ki',Ki,'Kd',Kd,'N',N,'b',b,'Kaw',Kaw, ...
    'Ff',Ff,'Vmax',Vmax,'Vmin',Vmin,'Target_speed',Target_speed);
savePIDTuning = @() writeTuningFiles(tuningFolder,gainData,comparison,searchHistory);
fprintf('To save this run, call savePIDTuning() in the Command Window.\n');

figure('Name','PID tuning comparison');
tiledlayout(3,1);
for panel = 1:3
    nexttile; hold on; grid on;
    for k = 1:4
        r = responses{k};
        if panel == 1, y = r.omega;
        elseif panel == 2, y = r.power;
        else, y = r.current;
        end
        plot(r.t,y,'LineWidth',1.3,'DisplayName',labels(k));
    end
    if panel == 1
        yline(Target_speed,'k:','Target','HandleVisibility','off');
        ylabel('\omega (rad/s)'); legend('Location','best');
    elseif panel == 2, ylabel('Terminal power (W)');
    else, ylabel('Current (A)'); xlabel('Time after step (s)');
    end
end

%% Write tuning files only when savePIDTuning() is called
function writeTuningFiles(folder,gainData,comparison,searchHistory)
    writetable(comparison,fullfile(folder,'motor_tuning_comparison.csv'));
    writetable(searchHistory,fullfile(folder,'motor_tuning_history.csv'));
    save(fullfile(folder,'tuned_motor_gains.mat'),'-struct','gainData');
    fprintf('PID tuning files saved in %s\n',folder);
end

%% Helper functions: evaluation, scoring, and search
function [m,r] = simulateGains(p,baseInput,cfg)
    names = {'Kp','Ki','Kd','N','b','Kaw'};
    input = baseInput;
    for j = 1:6, input = input.setVariable(names{j},p(j)); end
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
    omega = interp1(tw,w,t); voltage = interp1(tv,v,t); current = interp1(ti,i,t);
    t = t-cfg.stepTime; % Critical: remove the one-second command delay.
    power = voltage.*current;
    drawnPower = max(power,0);
    err = cfg.target-omega;
    S = stepinfo(omega,t,cfg.target,0,'SettlingTimeThreshold',0.02);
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

function score = designScore(m,cfg,profile)
    rise = m.RiseTime_s; settling = m.SettlingTime_s;
    if ~isfinite(rise), rise = 10*cfg.horizon; end
    if ~isfinite(settling), settling = 10*cfg.horizon; end
    terms = [rise/0.05,settling/0.15,m.EnergyDrawn_J/cfg.energyScale, ...
        m.PeakPower_W/cfg.powerScale,m.Overshoot_pct/max(cfg.maxOvershoot,0.01), ...
        m.SSE_pct/max(cfg.maxTailError,0.001)];
    cost = sum(cfg.weights(profile,:).*terms);
    % Feasible designs take priority over weighted tradeoffs. These are
    % numerical penalties, NOT guarantees of a feasible/global solution.
    violations = max([rise/cfg.maxRise,settling/cfg.maxSettling, ...
        m.Overshoot_pct/cfg.maxOvershoot,m.TailMaxError_pct/cfg.maxTailError, ...
        settling/(cfg.horizon-cfg.holdTime)]-1,0);
    if any(violations > 0), score = 1e3+1e3*sum(violations.^2)+cost;
    else, score = cost;
    end
    if ~isfinite(score), score = 1e12; end
end

function x = encodeGains(p,cfg)
    a = cfg.lower; z = cfg.upper;
    p(cfg.logColumns) = log10(p(cfg.logColumns));
    a(cfg.logColumns) = log10(a(cfg.logColumns));
    z(cfg.logColumns) = log10(z(cfg.logColumns));
    x = (p-a)./(z-a);
end

function p = decodeGains(x,cfg)
    a = cfg.lower; z = cfg.upper;
    a(cfg.logColumns) = log10(a(cfg.logColumns));
    z(cfg.logColumns) = log10(z(cfg.logColumns));
    p = a+x.*(z-a);
    p(cfg.logColumns) = 10.^p(cfg.logColumns);
end

function [gains,history] = searchGains(seeds,m0,baseInput,cfg)
    % Nested evaluation function caches trials and keeps all tested gains.
    X = encodeGains(seeds(1,:),cfg); P = seeds(1,:);
    M = m0; failures = ""; nFailed = 0;
    for j = 2:size(seeds,1), evaluate(encodeGains(seeds(j,:),cfg),1); end
    for j = 1:cfg.nRandom, evaluate(rand(1,6),1); end
    options = optimset('Display','off','MaxFunEvals',cfg.maxEvaluations, ...
        'MaxIter',cfg.maxEvaluations,'TolX',1e-3,'TolFun',1e-3);
    for profile = 1:3
        scores = arrayfun(@(m) designScore(m,cfg,profile),M);
        [~,best] = min(scores);
        fprintf('\nRefining %s profile...\n',cfg.profileNames(profile));
        fminsearch(@(x) evaluate(x,profile),X(best,:),options);
    end
    gains = zeros(3,6);
    for profile = 1:3
        scores = arrayfun(@(m) designScore(m,cfg,profile),M);
        [~,best] = min(scores); gains(profile,:) = P(best,:);
    end
    history = [array2table(P,'VariableNames',{'Kp','Ki','Kd','N','b','Kaw'}), ...
        struct2table(M(:)),table(failures(:),'VariableNames',{'SimulationError'})];
    if nFailed > 0
        warning('%d trials failed. See the SimulationError column in searchHistory.',nFailed);
    end

    function value = evaluate(x,profile)
        if any(~isfinite(x)) || any(x < 0) || any(x > 1)
            value = 1e12+sum((x-0.5).^2); return
        end
        match = find(max(abs(X-x),[],2) < 1e-12,1);
        if ~isempty(match), value = designScore(M(match),cfg,profile); return; end
        p = decodeGains(x,cfg); failure = "";
        try
            m = simulateGains(p,baseInput,cfg);
        catch err
            % Let Ctrl+C stop the run; do not silently swallow cancellation.
            if strcmp(err.identifier,'MATLAB:OperationTerminated'), rethrow(err); end
            m = m0; fields = fieldnames(m);
            for f = 1:numel(fields), m.(fields{f}) = Inf; end
            m.MeetsGoals = false;
            failure = string(err.message); nFailed = nFailed+1;
        end
        X(end+1,:) = x; P(end+1,:) = p; M(end+1) = m; failures(end+1) = failure;
        value = designScore(m,cfg,profile);
        if mod(size(P,1),10) == 0
            fprintf('Tested %d gain sets (%d simulation failures).\n',size(P,1),nFailed);
        end
    end
end
