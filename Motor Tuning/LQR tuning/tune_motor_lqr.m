%% Tune the continuous LQR in your hand-built LQR_tuning.slx model.
% Save beside LQR_tuning.slx in Motor Tuning. motor_setup.m and Motor.m
% must be on the path (normally in the parent folder).
% Requires MATLAB, Simulink, and Control System Toolbox; no Optimization
% Toolbox is needed. This is a bounded search, not a global-optimum proof.
%
% MODEL SETTINGS (configure manually; this script edits no blocks or wires):
% Step: time 1, initial 0, final Target_speed (capital T, lowercase s).
% Gains: Nbar_LQR on reference, K_omega on speed, K_current on current.
% Sum signs: +--. Saturation limits: Vmax and Vmin.
% Plant: ss_model, motor.ss_model, or State-Space using
% A_motor, B_motor, C_motor, D_motor. States/outputs: [theta;omega;current].
% Use one of these generic plant variables so motor selection updates it.
% Log scalar omega, voltage AFTER saturation, current into logsout.
% Single simulation output enabled; both motor states initially zero.
% Saved solver: ode15s, max step <= 1e-4 s, relative tolerance <= 1e-6,
% absolute tolerance <= 1e-9, stop time >= 4 s. No logging decimation.
% This version tests one positive speed step with no extra disturbances,
% noise, reference filters, or sampled controller. It checks that the logged
% voltage agrees with the continuous LQR law before beginning the search.
%
% SEARCH: grid over q_omega and q_current + fminsearch refinement.
% Fix r_voltage because scaling ALL weights by one factor preserves K.
% Every trial solves lqr again and recomputes nominal reference scaling.
% Performance is measured in the saturated Simulink model, not inferred
% from linear poles. Fixed-window drawn energy = integral(max(V*I,0)).
% This does not include driver losses or guarantee robustness to unknown loads.
%
% Docs: https://www.mathworks.com/help/control/ref/lti.lqr.html
% https://www.mathworks.com/help/simulink/slref/simulink.simulationinput.setvariable.html

%% 1. Initialize the motor objects, then select the motor on ONE line
clear saveLQRTuning;
tuningFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(fileparts(tuningFolder));
addpath(projectFolder);
motor_setup;

motor = motor_6v; % CHANGE THIS LINE to motor_12v to tune the 12 V motor.

motorName = string(motor.name);
Target_speed = 3000*2*pi/60; % rad/s, common target for either motor
Vmax = motor.max_voltage;
assert(isscalar(Vmax) && isfinite(Vmax) && Vmax > 0, ...
    'Set max_voltage when constructing each Motor object in motor_setup.');
Vmin = -Vmax;
ss_model = motor.ss_model;
[A_motor,B_motor,C_motor,D_motor] = ssdata(ss_model);

% Your class orders states as [theta;omega;current]. Design speed control
% using only [omega;current]; keep the full model as the simulation plant.
A_lqr = A_motor(2:3,2:3);
B_lqr = B_motor(2:3,:);
C_speed = [1 0];
assert(rank(ctrb(A_lqr,B_lqr)) == 2,'Selected speed model is not controllable.');

% Starting weights and their state/input scaling.
omega_scale = Target_speed;
current_scale = Vmax/motor.resistance;
q_omega = 1;
q_current = 0.1;
r_voltage = 0.1;
Q_lqr = diag([q_omega/omega_scale^2,q_current/current_scale^2]);
R_lqr = r_voltage/Vmax^2;
[K_LQR,~,poles_LQR] = lqr(A_lqr,B_lqr,Q_lqr,R_lqr);
K_omega = K_LQR(1);
K_current = K_LQR(2);
A_closed = A_lqr-B_lqr*K_LQR;
Nbar_LQR = -1/(C_speed*(A_closed\B_lqr));
speed_closed_LQR = ss(A_closed,B_lqr*Nbar_LQR,C_speed,0);
fprintf('\nSelected motor: %s (voltage limits %.4g to %.4g V)\n', ...
    motorName,Vmin,Vmax);

%% 2. Search settings and performance goals
cfg.target = Target_speed;
cfg.stepTime = 1;
cfg.horizon = 3;       % Compare all candidates over t=1 to t=4 seconds.
cfg.tailWindow = 0.5;  % Finite-window estimate of steady-state error.
cfg.holdTime = 0.25;
cfg.maxOvershoot = 1;  % percent
cfg.maxTailError = 0.1;% percent, worst error in last 0.5 s
cfg.maxRise = 0.10;    % seconds, 10-90% rise
cfg.maxSettling = 0.30;% seconds AFTER the step, +/-2% settling band
cfg.gridPoints = 7;   % 7-by-7 grid, followed by three local refinements
cfg.maxEvaluations = 75; % Per profile: roughly 280 total simulations.
cfg.selectedProfile = 2; % 1 Energy, 2 Balanced, 3 Fast
cfg.profileNames = ["Energy","Balanced","Fast"];
% Columns: rise, settling, fixed-window drawn energy, peak drawn power,
% overshoot, final-window speed bias. Scaled before weighting.
cfg.weights = [0.4 0.5 5.0 2.0 1.0 1.0; ...
               1.0 2.0 2.0 1.0 2.0 2.0; ...
               3.0 4.0 0.5 0.2 2.0 2.0];
cfg.motorName = motorName;
cfg.r_voltage = r_voltage; % Keep the starting voltage weight fixed.
cfg.lower = [-3,-4]; % log10([q_omega,q_current]) lower bounds
cfg.upper = [ 3, 2]; % q_omega: 0.001..1000, q_current: 0.0001..100
cfg.A = A_lqr; cfg.B = B_lqr; cfg.C = C_speed;
cfg.omegaScale = omega_scale; cfg.currentScale = current_scale;
cfg.Vmax = Vmax; cfg.Vmin = Vmin;
assert(cfg.target > 0 && cfg.r_voltage > 0,'Use positive target and input weight.');
start = log10([q_omega,q_current]);
assert(all(start >= cfg.lower & start <= cfg.upper), ...
    'Expand the search bounds to include the starting weights.');

%% 3. Select/load your model and pass the plant/reference variables
modelFile = fullfile(tuningFolder,'LQR_tuning.slx'); % Can be a hardcoded path.
if ~isfile(modelFile)
    [file,folder] = uigetfile('*.slx','Select your LQR Simulink model');
    assert(~isequal(file,0),'No model selected.');
    modelFile = fullfile(folder,file);
end
[~,model] = fileparts(modelFile);
load_system(modelFile);
% maxStep = str2double(get_param(model,'MaxStep'));
% assert(isfinite(maxStep) && maxStep > 0 && maxStep < 1e-4, ...
%     'Set the saved model maximum solver step to 1e-4 s, then rerun.');
%     print(maxStep)
baseInput = Simulink.SimulationInput(model);
names = {'motor','ss_model','A_motor','B_motor','C_motor','D_motor', ...
    'Target_speed','Vmax','Vmin'};
values = {motor,ss_model,A_motor,B_motor,C_motor,D_motor,Target_speed,Vmax,Vmin};
for k = 1:numel(names), baseInput = baseInput.setVariable(names{k},values{k}); end

%% 4. Baseline and preflight: stop early if the model is not wired as expected
baselineDesign = makeDesign(start,cfg);
[baselineMetrics,baselineResponse] = simulateDesign(baselineDesign,baseInput,cfg);
cfg.energyScale = max(baselineMetrics.EnergyDrawn_J,1e-9);
cfg.powerScale = max(baselineMetrics.PeakPower_W,1e-9);
disp('Starting LQR gains and response metrics:');
disp([struct2table(baselineDesign),struct2table(baselineMetrics)]);
fprintf('Times are measured after the step at t=1 s.\n');

%% 5. Search the weights using the actual saturated model
[best,searchHistory] = searchWeights(start,baselineDesign,baselineMetrics,baseInput,cfg);

%% 6. Compare the baseline and the three selected profiles
designs = [baselineDesign;best(:)];
metrics = repmat(baselineMetrics,4,1);
responses = cell(4,1); responses{1} = baselineResponse;
for k = 2:4, [metrics(k),responses{k}] = simulateDesign(designs(k),baseInput,cfg); end
labels = ["Baseline",cfg.profileNames]';
comparison = [table(labels,'VariableNames',{'Choice'}), ...
    struct2table(designs),struct2table(metrics)];
disp(comparison);
if ~any(comparison.MeetsGoals(2:end))
    warning('No tested LQR met every goal. Inspect results or increase the search budget.');
end

%% 7. Leave the selected design in the workspace
chosen = best(cfg.selectedProfile);
q_omega = chosen.q_omega; q_current = chosen.q_current; r_voltage = chosen.r_voltage;
Q_lqr = diag([chosen.Q_speed,chosen.Q_current]); R_lqr = chosen.R_voltage;
K_omega = chosen.K_omega; K_current = chosen.K_current;
K_LQR = [K_omega,K_current]; Nbar_LQR = chosen.Nbar_LQR;
A_closed = A_lqr-B_lqr*K_LQR;
poles_LQR = eig(A_closed);
speed_closed_LQR = ss(A_closed,B_lqr*Nbar_LQR,C_speed,0);
fprintf('\nSelected %s profile:\n',cfg.profileNames(cfg.selectedProfile));
fprintf('q_omega=%.12g; q_current=%.12g; r_voltage=%.12g;\n', ...
    q_omega,q_current,r_voltage);
fprintf('K_omega=%.12g; K_current=%.12g; Nbar_LQR=%.12g;\n', ...
    K_omega,K_current,Nbar_LQR);

%% 8. Prepare an optional export for this run
gainData = struct('q_omega',q_omega,'q_current',q_current,'r_voltage',r_voltage, ...
    'Q_lqr',Q_lqr,'R_lqr',R_lqr,'K_LQR',K_LQR,'K_omega',K_omega, ...
    'K_current',K_current,'Nbar_LQR',Nbar_LQR,'Target_speed',Target_speed, ...
    'Vmax',Vmax,'Vmin',Vmin,'motorName',motorName);
runSettings = table(motorName,string(modelFile),Target_speed,Vmax,Vmin,cfg.stepTime, ...
    cfg.horizon,cfg.maxOvershoot,cfg.maxTailError,cfg.maxRise,cfg.maxSettling, ...
    cfg.gridPoints,cfg.maxEvaluations,cfg.profileNames(cfg.selectedProfile), ...
    'VariableNames',{'MotorName','ModelFile','TargetSpeed_rad_s','Vmax_V','Vmin_V','StepTime_s', ...
    'Window_s','MaxOvershoot_pct','MaxTailError_pct','MaxRiseTime_s', ...
    'MaxSettlingTime_s','GridPointsPerAxis','MaxEvaluationsPerProfile','SelectedProfile'});
objectiveWeights = [table(cfg.profileNames','VariableNames',{'Profile'}), ...
    array2table(cfg.weights,'VariableNames',{'RiseTime','SettlingTime', ...
    'Energy','PeakPower','Overshoot','SteadyStateError'})];
resultData = struct;
resultData.cfg = cfg;
resultData.comparison = comparison;
resultData.searchHistory = searchHistory;
resultData.responses = responses;
saveLQRTuning = @() writeTuningFiles(tuningFolder,gainData,resultData, ...
    runSettings,objectiveWeights);
fprintf('To save this run, call saveLQRTuning() in the Command Window.\n');

%% 9. Compare speed, electrical power, and current
figure('Name','LQR tuning comparison'); tiledlayout(3,1);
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

%% Write tuning files only when saveLQRTuning() is called
function writeTuningFiles(folder,gainData,resultData,runSettings,objectiveWeights)
    reportFile = fullfile(folder,'lqr_tuning_report.xlsx');
    writetable(excelValues(resultData.searchHistory),reportFile, ...
        'Sheet','All Trials','WriteMode','replacefile');
    writetable(excelValues(resultData.comparison),reportFile,'Sheet','Comparison');
    writetable(runSettings,reportFile,'Sheet','Run Settings');
    writetable(objectiveWeights,reportFile,'Sheet','Objective Weights');
    save(fullfile(folder,'lqr_tuning_results.mat'),'-struct','resultData');
    save(fullfile(folder,'tuned_lqr_gains.mat'),'-struct','gainData');
    fprintf('LQR tuning files saved in %s\n',folder);
end

%% Helper: turn weights into LQR gains and nominal reference scaling
function d = makeDesign(logWeights,cfg)
    q = 10.^logWeights;
    d.q_omega = q(1); d.q_current = q(2); d.r_voltage = cfg.r_voltage;
    d.Q_speed = q(1)/cfg.omegaScale^2;
    d.Q_current = q(2)/cfg.currentScale^2;
    d.R_voltage = cfg.r_voltage/cfg.Vmax^2;
    K = lqr(cfg.A,cfg.B,diag([d.Q_speed,d.Q_current]),d.R_voltage);
    Ac = cfg.A-cfg.B*K;
    assert(all(real(eig(Ac)) < 0),'LQR speed/current design is not stable.');
    d.K_omega = K(1); d.K_current = K(2);
    d.Nbar_LQR = -1/(cfg.C*(Ac\cfg.B));
    assert(all(isfinite([K,d.Nbar_LQR])),'Design returned nonfinite gains.');
end

%% Helper: simulate the saved model, then calculate response metrics
function [m,r] = simulateDesign(d,baseInput,cfg)
    input = baseInput;
    names = {'K_omega','K_current','K_LQR','Nbar_LQR','q_omega','q_current', ...
        'r_voltage','Q_lqr','R_lqr'};
    values = {d.K_omega,d.K_current,[d.K_omega,d.K_current],d.Nbar_LQR, ...
        d.q_omega,d.q_current,d.r_voltage,diag([d.Q_speed,d.Q_current]),d.R_voltage};
    for k = 1:numel(names), input = input.setVariable(names{k},values{k}); end
    out = sim(input);
    assert(any(strcmp(who(out),'logsout')), ...
        'Missing logsout: enable signal logging and mark omega, voltage, current.');
    [tw,w] = signalData(out.logsout,'omega');
    [tv,v] = signalData(out.logsout,'voltage');
    [ti,i] = signalData(out.logsout,'current');
    endTime = cfg.stepTime+cfg.horizon;
    assert(min([tw(end),tv(end),ti(end)]) >= endTime-1e-9, ...
        'Saved stop time must be at least %.4g s. Log the entire run.',endTime);
    assert(max([tw(1),tv(1),ti(1)]) <= cfg.stepTime, ...
        'Logging must include the step. Disable logging data-point limits.');
    before = tw < cfg.stepTime-1e-6;
    assert(~any(abs(w(before)) > 0.01*cfg.target), ...
        'Motor moves before t=1 s: check step time and initial states.');
    t = unique([cfg.stepTime;tw;tv;ti;endTime;endTime-cfg.tailWindow]);
    t = t(t >= cfg.stepTime & t <= endTime);
    omega = interp1(tw,w,t); voltage = interp1(tv,v,t); current = interp1(ti,i,t);
    t = t-cfg.stepTime;
    % Check actual applied voltage against the stated continuous LQR law.
    % This detects hardcoded/stale gains, wrong signs, and wrong log signals.
    expectedV = min(max(d.Nbar_LQR*cfg.target-d.K_omega*omega- ...
        d.K_current*current,cfg.Vmin),cfg.Vmax);
    check = t > 0.001; % Exclude event-time interpolation right at the step.
    assert(max(abs(voltage(check)-expectedV(check))) < max(0.02,0.005*cfg.Vmax), ...
        ['Logged voltage does not match the LQR law. Use gain variables ' ...
        'Nbar_LQR, K_omega, K_current; Sum +--; limits Vmin/Vmax. ' ...
        'Log applied voltage, and set Step final value to Target_speed.']);
    power = voltage.*current; drawnPower = max(power,0);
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
    m.SSE_pct = 100*abs(trapz(t(tail),err(tail))/cfg.tailWindow)/cfg.target;
    m.TailMaxError_pct = 100*max(abs(err(tail)))/cfg.target;
    m.EnergyDrawn_J = trapz(t,drawnPower);
    m.NetEnergy_J = trapz(t,power);
    m.AverageDrawnPower_W = m.EnergyDrawn_J/cfg.horizon;
    m.PeakPower_W = max(drawnPower);
    m.PeakCurrent_A = max(abs(current));
    m.EnergyToSettle_J = NaN;
    if isfinite(settling)
        m.EnergyToSettle_J = interp1(t,cumtrapz(t,drawnPower),settling);
    end
    m.MeetsGoals = isfinite(m.RiseTime_s) && isfinite(settling) && ...
        m.RiseTime_s <= cfg.maxRise && settling <= cfg.maxSettling && ...
        settling <= cfg.horizon-cfg.holdTime && ...
        m.Overshoot_pct <= cfg.maxOvershoot && m.TailMaxError_pct <= cfg.maxTailError;
    r = struct('t',t,'omega',omega,'voltage',voltage,'current',current,'power',power);
end

%% Helper: grid and local refinement, with a record of every simulated design
function [best,history] = searchWeights(start,d0,m0,baseInput,cfg)
    X = start; D = d0; M = m0; errors = "";
    for a = linspace(cfg.lower(1),cfg.upper(1),cfg.gridPoints)
        for b = linspace(cfg.lower(2),cfg.upper(2),cfg.gridPoints)
            evaluate([a,b],1);
        end
    end
    options = optimset('Display','off','MaxFunEvals',cfg.maxEvaluations, ...
        'MaxIter',cfg.maxEvaluations,'TolX',1e-3,'TolFun',1e-3);
    for profile = 1:3
        scores = arrayfun(@(m) designScore(m,cfg,profile),M);
        [~,index] = min(scores);
        fprintf('\nRefining %s profile...\n',cfg.profileNames(profile));
        fminsearch(@(x) evaluate(x,profile),X(index,:),options);
    end
    best = repmat(d0,3,1);
    for profile = 1:3
        scores = arrayfun(@(m) designScore(m,cfg,profile),M);
        [~,index] = min(scores); best(profile) = D(index);
    end
    history = [table((1:numel(D))','VariableNames',{'Trial'}), ...
        struct2table(D(:)),struct2table(M(:)), ...
        table(errors(:),'VariableNames',{'SimulationError'})];
    history.SimulationOK = strlength(history.SimulationError) == 0;
    if any(~history.SimulationOK)
        warning('%d trials failed. See the SimulationError column in searchHistory.', ...
            sum(~history.SimulationOK));
    end

    function value = evaluate(x,profile)
        if any(~isfinite(x)) || any(x < cfg.lower) || any(x > cfg.upper)
            value = 1e12+sum((x-start).^2); return
        end
        index = find(max(abs(X-x),[],2) < 1e-10,1);
        if ~isempty(index), value = designScore(M(index),cfg,profile); return; end
        message = ""; d = d0;
        try
            d = makeDesign(x,cfg);
            m = simulateDesign(d,baseInput,cfg);
        catch err
            if strcmp(err.identifier,'MATLAB:OperationTerminated'), rethrow(err); end
            % Preserve attempted weights, but never report old gains as new.
            if isequal(d,d0)
                fields = fieldnames(d);
                for j = 1:numel(fields), d.(fields{j}) = NaN; end
                d.q_omega = 10^x(1); d.q_current = 10^x(2);
                d.r_voltage = cfg.r_voltage;
            end
            m = m0; fields = fieldnames(m);
            for j = 1:numel(fields), m.(fields{j}) = Inf; end
            m.MeetsGoals = false; message = string(err.message);
        end
        X(end+1,:) = x; D(end+1) = d; M(end+1) = m; errors(end+1) = message;
        value = designScore(m,cfg,profile);
        if mod(numel(D),10) == 0
            fprintf('Tested %d designs (%d simulation failures).\n',numel(D), ...
                sum(strlength(errors) > 0));
        end
    end
end


function T = excelValues(T)
    % Excel has no numeric Inf/NaN. Write these explicitly as text while
    % keeping finite values numeric for Excel sorting, filtering, and plots.
    % Inf settling time = no settling observed; NaN = unavailable metric.
    for column = 1:width(T)
        name = T.Properties.VariableNames{column};
        values = T.(name);
        if isnumeric(values) && any(~isfinite(values(:)))
            cells = num2cell(values);
            cells(isnan(values)) = {'NaN'};
            cells(isinf(values) & values > 0) = {'Inf'};
            cells(isinf(values) & values < 0) = {'-Inf'};
            T.(name) = cells;
        end
    end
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
