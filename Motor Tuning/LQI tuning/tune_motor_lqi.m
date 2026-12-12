%% Tune the continuous LQI in your hand-built LQI_tuning.slx model.
% Save beside LQI_tuning.slx in Motor Tuning. motor_setup.m and Motor.m
% must be on the path (normally in the parent folder).
% Requires MATLAB, Simulink, and Control System Toolbox; no Optimization
% Toolbox is needed. This is a bounded search, not a global-optimum proof.
%
% MODEL SETTINGS (configure manually; this script edits no blocks or wires):
% Step: time 1, initial 0, final Target_speed (capital T, lowercase s).
% Step minus speed -> K_integral_LQI -> Sum(++) -> Integrator (IC 0).
% The other ++ input is Kaw_LQI*(Vlimited-Vrequested).
% Main voltage command: integral_voltage - K_omega_LQI*omega
%                                         - K_current_LQI*current.
% Main Sum signs: +--. Saturation limits: Vmax and Vmin. No Nbar branch.
% Plant: ss_model, motor.ss_model, or State-Space using
% A_motor, B_motor, C_motor, D_motor. States/outputs: [theta;omega;current].
% Use one of these generic plant variables so motor selection updates it.
% Log omega, voltage AFTER saturation, current, and the CONTROLLER Integrator
% output named integral_voltage into logsout. Integral gain is BEFORE it.
% Single simulation output enabled; both motor states initially zero.
% Saved solver: ode15s, max step <= 1e-4 s, relative tolerance <= 1e-6,
% absolute tolerance <= 1e-9, stop time >= 4 s. No logging decimation.
% This version tests one positive speed step with no extra disturbances,
% noise, reference filters, or sampled controller. It checks that the logged
% voltage and integral state agree with the continuous LQI/anti-windup law.
%
% SEARCH: local 3-D weight grid + random exploration + fminsearch refinement.
% Fix r_voltage because scaling ALL weights by one factor preserves K.
% Search q_omega, q_current, q_integral, and Kaw_LQI in logarithmic coordinates.
% Every trial solves lqi again. The anti-windup gain is tuned separately from Q.
% Performance is measured in the saturated Simulink model, not inferred
% from linear poles. Fixed-window drawn energy = integral(max(V*I,0)).
% This does not include driver losses or guarantee robustness to unknown loads.
%
% Docs: https://www.mathworks.com/help/control/ref/ss.lqi.html
% https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html
% https://www.mathworks.com/help/simulink/slref/simulink.simulationinput.setvariable.html

%% 1. Initialize the motor objects, then select the motor on ONE line
clear saveLQITuning;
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
A_speed = A_motor(2:3,2:3);
B_speed = B_motor(2:3,:);
C_speed = [1 0];
plant_speed = ss(A_speed,B_speed,C_speed,0); % ONE tracked output: speed.
assert(rank(ctrb(A_speed,B_speed)) == 2,'Selected speed model is not controllable.');

% Starting weights and their state/input scaling.
omega_scale = Target_speed;
current_scale = Vmax/motor.resistance;
q_omega = 1;
q_current = 0.1;
q_integral = 1;
r_voltage = 0.1;
integral_time_scale = 0.05; % s: normalization, not an integrator time setting.
integral_scale = omega_scale*integral_time_scale;
Q_lqi = diag([q_omega/omega_scale^2,q_current/current_scale^2, ...
    q_integral/integral_scale^2]);
R_lqi = r_voltage/Vmax^2;
[K_LQI,~,poles_LQI] = lqi(plant_speed,Q_lqi,R_lqi);
K_omega_LQI = K_LQI(1);
K_current_LQI = K_LQI(2);
K_integral_LQI = -K_LQI(3); % u = -K*[omega;current;integral(error)].
Taw_LQI = 0.02;
Kaw_LQI = 1/Taw_LQI;
A_aug = [A_speed,zeros(2,1);-C_speed,0];
B_aug = [B_speed;0];
speed_closed_LQI = ss(A_aug-B_aug*K_LQI,[0;0;1],[C_speed,0],0);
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
cfg.gridPoints = 3;   % 3^3 weight grid near baseline, with starting Kaw.
cfg.nRandom = 24;     % Wider exploration across all four search variables.
cfg.maxEvaluations = 100; % Per profile: roughly 355 total simulations.
cfg.selectedProfile = 2; % 1 Energy, 2 Balanced, 3 Fast
cfg.profileNames = ["Energy","Balanced","Fast"];
% Columns: rise, settling, fixed-window drawn energy, peak drawn power,
% overshoot, final-window speed bias. Scaled before weighting.
cfg.weights = [0.4 0.5 5.0 2.0 1.0 1.0; ...
               1.0 2.0 2.0 1.0 2.0 2.0; ...
               3.0 4.0 0.5 0.2 2.0 2.0];
cfg.motorName = motorName;
cfg.r_voltage = r_voltage; % Keep the starting voltage weight fixed.
cfg.lower = [-3,-4,-4,0]; % log10([q_omega,q_current,q_integral,Kaw_LQI])
cfg.upper = [ 3, 2, 3,3]; % Kaw from 1 to 1000 1/s.
cfg.A = A_speed; cfg.B = B_speed; cfg.C = C_speed;
cfg.plant = plant_speed;
cfg.Aaug = A_aug; cfg.Baug = B_aug;
cfg.omegaScale = omega_scale; cfg.currentScale = current_scale;
cfg.integralScale = integral_scale;
cfg.Vmax = Vmax; cfg.Vmin = Vmin;
cfg.resistance = motor.resistance; cfg.backEMF = motor.back_emf_const;
assert(cfg.target > 0 && cfg.r_voltage > 0,'Use positive target and input weight.');
start = log10([q_omega,q_current,q_integral,Kaw_LQI]);
assert(all(start >= cfg.lower & start <= cfg.upper), ...
    'Expand the search bounds to include the starting weights.');
rng(7); % Repeatable random starting points.

%% 3. Select/load your model and pass the plant/reference variables
modelFile = fullfile(tuningFolder,'LQI_tuning.slx'); % Can be a hardcoded path.
if ~isfile(modelFile)
    [file,folder] = uigetfile('*.slx','Select your LQI Simulink model');
    assert(~isequal(file,0),'No model selected.');
    modelFile = fullfile(folder,file);
end
[~,model] = fileparts(modelFile);
load_system(modelFile);
maxStep = str2double(get_param(model,'MaxStep'));
assert(isfinite(maxStep) && maxStep > 0 && maxStep <= 1e-4, ...
    'Set the saved model maximum solver step to 1e-4 s, then rerun.');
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
disp('Starting LQI gains and response metrics:');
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
    warning('No tested LQI met every goal. Inspect results or increase the search budget.');
end

%% 7. Leave the selected design in the workspace
chosen = best(cfg.selectedProfile);
q_omega = chosen.q_omega; q_current = chosen.q_current;
q_integral = chosen.q_integral; r_voltage = chosen.r_voltage;
Q_lqi = diag([chosen.Q_speed,chosen.Q_current,chosen.Q_integral]);
R_lqi = chosen.R_voltage;
K_omega_LQI = chosen.K_omega_LQI; K_current_LQI = chosen.K_current_LQI;
K_integral_LQI = chosen.K_integral_LQI;
K_LQI = [K_omega_LQI,K_current_LQI,-K_integral_LQI];
Kaw_LQI = chosen.Kaw_LQI; Taw_LQI = chosen.Taw_LQI;
A_closed = A_aug-B_aug*K_LQI;
poles_LQI = eig(A_closed);
speed_closed_LQI = ss(A_closed,[0;0;1],[C_speed,0],0);
fprintf('\nSelected %s profile:\n',cfg.profileNames(cfg.selectedProfile));
fprintf('q_omega=%.12g; q_current=%.12g; q_integral=%.12g; r_voltage=%.12g;\n', ...
    q_omega,q_current,q_integral,r_voltage);
fprintf('K_omega_LQI=%.12g; K_current_LQI=%.12g; K_integral_LQI=%.12g; Kaw_LQI=%.12g;\n', ...
    K_omega_LQI,K_current_LQI,K_integral_LQI,Kaw_LQI);

%% 8. Prepare an optional export for this run
gainData = struct('q_omega',q_omega,'q_current',q_current,'q_integral',q_integral, ...
    'r_voltage',r_voltage,'Q_lqi',Q_lqi,'R_lqi',R_lqi,'K_LQI',K_LQI, ...
    'K_omega_LQI',K_omega_LQI,'K_current_LQI',K_current_LQI, ...
    'K_integral_LQI',K_integral_LQI,'Kaw_LQI',Kaw_LQI,'Taw_LQI',Taw_LQI, ...
    'Target_speed',Target_speed,'Vmax',Vmax,'Vmin',Vmin,'motorName',motorName);
runSettings = table(motorName,string(modelFile),Target_speed,Vmax,Vmin,cfg.stepTime, ...
    cfg.horizon,cfg.maxOvershoot,cfg.maxTailError,cfg.maxRise,cfg.maxSettling, ...
    cfg.gridPoints,cfg.nRandom,cfg.maxEvaluations,integral_time_scale, ...
    cfg.profileNames(cfg.selectedProfile), ...
    'VariableNames',{'MotorName','ModelFile','TargetSpeed_rad_s','Vmax_V','Vmin_V','StepTime_s', ...
    'Window_s','MaxOvershoot_pct','MaxTailError_pct','MaxRiseTime_s', ...
    'MaxSettlingTime_s','GridPointsPerWeight','RandomTrials', ...
    'MaxEvaluationsPerProfile','IntegralNormalizationTime_s','SelectedProfile'});
objectiveWeights = [table(cfg.profileNames','VariableNames',{'Profile'}), ...
    array2table(cfg.weights,'VariableNames',{'RiseTime','SettlingTime', ...
    'Energy','PeakPower','Overshoot','SteadyStateError'})];
resultData = struct;
resultData.cfg = cfg;
resultData.comparison = comparison;
resultData.searchHistory = searchHistory;
resultData.responses = responses;
saveLQITuning = @() writeTuningFiles(tuningFolder,gainData,resultData, ...
    runSettings,objectiveWeights);
fprintf('To save this run, call saveLQITuning() in the Command Window.\n');

%% 9. Compare speed, electrical power, and current
figure('Name','LQI tuning comparison'); tiledlayout(3,1);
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

%% Write tuning files only when saveLQITuning() is called
function writeTuningFiles(folder,gainData,resultData,runSettings,objectiveWeights)
    reportFile = fullfile(folder,'lqi_tuning_report.xlsx');
    writetable(excelValues(resultData.searchHistory),reportFile, ...
        'Sheet','All Trials','WriteMode','replacefile');
    writetable(excelValues(resultData.comparison),reportFile,'Sheet','Comparison');
    writetable(runSettings,reportFile,'Sheet','Run Settings');
    writetable(objectiveWeights,reportFile,'Sheet','Objective Weights');
    save(fullfile(folder,'lqi_tuning_results.mat'),'-struct','resultData');
    save(fullfile(folder,'tuned_lqi_gains.mat'),'-struct','gainData');
    fprintf('LQI tuning files saved in %s\n',folder);
end

%% Helper: compute all three LQI gains and the independent anti-windup gain
function d = makeDesign(logWeights,cfg)
    q = 10.^logWeights;
    d.q_omega = q(1); d.q_current = q(2); d.q_integral = q(3);
    d.r_voltage = cfg.r_voltage;
    d.Q_speed = q(1)/cfg.omegaScale^2;
    d.Q_current = q(2)/cfg.currentScale^2;
    d.Q_integral = q(3)/cfg.integralScale^2;
    d.R_voltage = cfg.r_voltage/cfg.Vmax^2;
    K = lqi(cfg.plant,diag([d.Q_speed,d.Q_current,d.Q_integral]),d.R_voltage);
    Ac = cfg.Aaug-cfg.Baug*K;
    assert(all(real(eig(Ac)) < 0),'LQI speed/current design is not stable.');
    d.K_omega_LQI = K(1); d.K_current_LQI = K(2);
    d.K_integral_LQI = -K(3);
    d.Kaw_LQI = q(4); d.Taw_LQI = 1/q(4);
    assert(all(isfinite(K)) && d.K_integral_LQI > 0, ...
        'Check motor sign conventions: expected finite gains and positive integral gain.');
end

%% Helper: simulate the saved model, then calculate response metrics
function [m,r] = simulateDesign(d,baseInput,cfg)
    input = baseInput;
    names = {'K_omega_LQI','K_current_LQI','K_integral_LQI','K_LQI', ...
        'Kaw_LQI','Taw_LQI','q_omega','q_current','q_integral', ...
        'r_voltage','Q_lqi','R_lqi'};
    values = {d.K_omega_LQI,d.K_current_LQI,d.K_integral_LQI, ...
        [d.K_omega_LQI,d.K_current_LQI,-d.K_integral_LQI],d.Kaw_LQI,d.Taw_LQI, ...
        d.q_omega,d.q_current,d.q_integral,d.r_voltage, ...
        diag([d.Q_speed,d.Q_current,d.Q_integral]),d.R_voltage};
    for k = 1:numel(names), input = input.setVariable(names{k},values{k}); end
    out = sim(input);
    assert(any(strcmp(who(out),'logsout')), ...
        'Missing logsout: log omega, voltage, current, integral_voltage.');
    [tw,w] = signalData(out.logsout,'omega');
    [tv,v] = signalData(out.logsout,'voltage');
    [ti,i] = signalData(out.logsout,'current');
    [tz,z] = signalData(out.logsout,'integral_voltage');
    endTime = cfg.stepTime+cfg.horizon;
    assert(min([tw(end),tv(end),ti(end),tz(end)]) >= endTime-1e-9, ...
        'Saved stop time must be at least %.4g s. Log the entire run.',endTime);
    assert(max([tw(1),tv(1),ti(1),tz(1)]) <= cfg.stepTime, ...
        'Logging must include the step. Disable logging data-point limits.');
    before = tw < cfg.stepTime-1e-6;
    assert(~any(abs(w(before)) > 0.01*cfg.target), ...
        'Motor moves before t=1 s: check step time and initial states.');
    t = unique([cfg.stepTime;tw;tv;ti;tz;endTime;endTime-cfg.tailWindow]);
    t = t(t >= cfg.stepTime & t <= endTime);
    omega = interp1(tw,w,t); voltage = interp1(tv,v,t); current = interp1(ti,i,t);
    integralVoltage = interp1(tz,z,t);
    t = t-cfg.stepTime;
    % Check output order and the stated continuous control law.
    currentBound = (max(abs(voltage))+cfg.backEMF*max(abs(omega)))/cfg.resistance;
    assert(max(abs(current)) <= 1.05*currentBound+1e-5, ...
        'Check Demux output order: 2=omega, 3=current, for the original Motor.m.');
    requestedV = integralVoltage-d.K_omega_LQI*omega-d.K_current_LQI*current;
    expectedV = min(max(requestedV,cfg.Vmin),cfg.Vmax);
    check = t > 0.001; % Exclude event-time interpolation right at the step.
    assert(max(abs(voltage(check)-expectedV(check))) < max(0.02,0.005*cfg.Vmax), ...
        ['Logged voltage does not match the LQI law. Main Sum: integral_voltage ' ...
        '-K_omega_LQI*omega-K_current_LQI*current; limits Vmin/Vmax.']);
    err = cfg.target-omega;
    integralRate = d.K_integral_LQI*err+d.Kaw_LQI*(voltage-requestedV);
    expectedIntegral = integralVoltage(1)+cumtrapz(t,integralRate);
    integralResidual = max(abs(integralVoltage-expectedIntegral));
    assert(abs(integralVoltage(1)) < 1e-5, ...
        'Set the controller Integrator initial condition to zero.');
    assert(integralResidual < 0.02+0.01*max(abs(integralVoltage)), ...
        ['Integral branch mismatch: error -> K_integral_LQI -> Sum(++) -> ' ...
        'Integrator. Other ++ input: Kaw_LQI*(Vlimited-Vrequested). ' ...
        'Check gain names, sign, and solver/logging resolution.']);
    power = voltage.*current; drawnPower = max(power,0);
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
    m.IntegralBalanceError_V = integralResidual;
    m.EnergyToSettle_J = NaN;
    if isfinite(settling)
        m.EnergyToSettle_J = interp1(t,cumtrapz(t,drawnPower),settling);
    end
    m.MeetsGoals = isfinite(m.RiseTime_s) && isfinite(settling) && ...
        m.RiseTime_s <= cfg.maxRise && settling <= cfg.maxSettling && ...
        settling <= cfg.horizon-cfg.holdTime && ...
        m.Overshoot_pct <= cfg.maxOvershoot && m.TailMaxError_pct <= cfg.maxTailError;
    r = struct('t',t,'omega',omega,'voltage',voltage,'current',current, ...
        'power',power,'integral_voltage',integralVoltage);
end

%% Helper: grid and local refinement, with a record of every simulated design
function [best,history] = searchWeights(start,d0,m0,baseInput,cfg)
    X = start; D = d0; M = m0; errors = "";
    for a = linspace(max(cfg.lower(1),start(1)-1),min(cfg.upper(1),start(1)+1),cfg.gridPoints)
        for b = linspace(max(cfg.lower(2),start(2)-1),min(cfg.upper(2),start(2)+1),cfg.gridPoints)
            for c = linspace(max(cfg.lower(3),start(3)-1),min(cfg.upper(3),start(3)+1),cfg.gridPoints)
                evaluate([a,b,c,start(4)],1);
            end
        end
    end
    for k = 1:cfg.nRandom, evaluate(cfg.lower+rand(1,4).*(cfg.upper-cfg.lower),1); end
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
                d.q_integral = 10^x(3); d.r_voltage = cfg.r_voltage;
                d.Kaw_LQI = 10^x(4); d.Taw_LQI = 1/d.Kaw_LQI;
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
