function [results,saveTuning] = tune_motor_lq(controller,motors,tuningFolder)
%TUNE_MOTOR_LQ Tune both voltage variants in a saved LQR or LQI model.
    cfg = searchSettings(controller);
    model = [controller '_tuning'];
    modelFile = fullfile(tuningFolder,[model '.slx']);
    assert(isfile(modelFile),'Could not find %s.',modelFile);
    load_system(modelFile);
    maxStep = str2double(get_param(model,'MaxStep'));
    assert(isfinite(maxStep) && maxStep > 0 && maxStep <= 1e-4, ...
        'Set the saved model maximum solver step to 1e-4 s, then rerun.');

    results(1) = tuneMotor(motors{1},model,cfg);
    results(2) = tuneMotor(motors{2},model,cfg);
    saveTuning = @() writeTuningFiles(tuningFolder,controller,results);
    for k = 1:numel(results)
        plotComparison(results(k),cfg.target,controller);
    end
end

function cfg = searchSettings(controller)
    cfg.isLQI = strcmp(controller,'LQI');
    cfg.target = 3000*2*pi/60;
    cfg.stepTime = 1;
    cfg.horizon = 3;
    cfg.tailWindow = 0.5;
    cfg.holdTime = 0.25;
    cfg.maxOvershoot = 1;
    cfg.maxTailError = 0.1;
    cfg.maxRise = 0.10;
    cfg.maxSettling = 0.30;
    cfg.r_voltage = 0.1;
    cfg.randomSeed = 7;
    cfg.maxEvaluations = 40;
    cfg.selectedProfile = 2;
    cfg.profileNames = ["Energy","Balanced","Fast"];
    cfg.weights = [0.4 0.5 5.0 2.0 1.0 1.0; ...
                   1.0 2.0 2.0 1.0 2.0 2.0; ...
                   3.0 4.0 0.5 0.2 2.0 2.0];

    % Search log10 weights. Voltage weight fixes the common cost scale.
    if cfg.isLQI
        cfg.lower = [-3 -4 -4 0];
        cfg.upper = [3 2 3 3];
        cfg.gridAxes = {[-1 0 1],[-2 -1 0],[-1 0 1],log10(50)};
        cfg.nRandom = 18;
        cfg.weightNames = {'q_omega','q_current','q_integral','Kaw_LQI'};
        cfg.gainNames = {'K_omega_LQI','K_current_LQI','K_integral_LQI','Kaw_LQI'};
    else
        cfg.lower = [-3 -4];
        cfg.upper = [3 2];
        cfg.gridAxes = {linspace(-3,3,5),linspace(-4,2,5)};
        cfg.nRandom = 0;
        cfg.weightNames = {'q_omega','q_current'};
        cfg.gainNames = {'K_omega','K_current','Nbar_LQR'};
    end
end

function result = tuneMotor(motor,model,cfg)
    [A,B] = ssdata(motor.ss_model);
    cfg.A = A(2:3,2:3);
    cfg.B = B(2:3,:);
    cfg.C = [1 0];
    cfg.plant = ss(cfg.A,cfg.B,cfg.C,0);
    cfg.Vmax = motor.max_voltage;
    cfg.Vmin = -cfg.Vmax;
    cfg.resistance = motor.resistance;
    cfg.backEMF = motor.back_emf_const;
    cfg.stateScales = [cfg.target cfg.Vmax/motor.resistance];
    if cfg.isLQI
        cfg.stateScales(3) = 0.05*cfg.target;
    end

    holdVoltage = cfg.target/dcgain(motor.omega_tf);
    assert(isfinite(holdVoltage) && holdVoltage > 0 && holdVoltage < cfg.Vmax, ...
        'The target speed is outside the modeled steady-state range of %s.',motor.name);
    holdCurrent = dcgain(motor.current_tf)*holdVoltage;
    cfg.energyScale = 0.5*motor.inertia_total*cfg.target^2 + ...
        cfg.horizon*holdVoltage*holdCurrent;
    cfg.powerScale = cfg.Vmax^2/motor.resistance;

    input = Simulink.SimulationInput(model);
    input = input.setVariable('ss_model',motor.ss_model);
    input = input.setVariable('Target_speed',cfg.target);
    input = input.setVariable('Vmax',cfg.Vmax);
    input = input.setVariable('Vmin',cfg.Vmin);
    input = input.setModelParameter('StopTime',num2str(cfg.stepTime+cfg.horizon,16), ...
        'FastRestart','on');
    restartCleanup = onCleanup(@() set_param(model,'FastRestart','off'));

    fprintf('\nTuning %s for %s at %.0f rpm\n',model,motor.name,cfg.target*60/(2*pi));
    [selected,history,logWeights] = searchWeights(input,cfg);
    comparison = [table(cfg.profileNames(:),'VariableNames',{'Profile'}),history(selected,:)];
    disp(comparison(:,{'Profile','RiseTime_s','SettlingTime_s','Overshoot_pct', ...
        'EnergyDrawn_J','PeakCurrent_A','MeetsGoals'}));
    if ~comparison.MeetsGoals(cfg.selectedProfile)
        warning('The selected %s profile for %s missed at least one goal.', ...
            cfg.profileNames(cfg.selectedProfile),motor.name);
    end

    responses = cell(height(comparison),1);
    for k = 1:height(comparison)
        d = makeDesign(logWeights(selected(k),:),cfg);
        [~,responses{k}] = simulateDesign(d,input,cfg);
    end
    gains = makeDesign(logWeights(selected(cfg.selectedProfile),:),cfg);
    gains.Vmax = cfg.Vmax;
    gains.Vmin = cfg.Vmin;
    gains.Target_speed = cfg.target;
    gains.motorName = string(motor.name);

    result.Motor = string(motor.name);
    result.Gains = gains;
    result.Comparison = comparison;
    result.History = history;
    result.Responses = responses;
    result.Settings = settingsTable(motor,cfg,holdVoltage);
    result.Weights = [table(cfg.profileNames(:),'VariableNames',{'Profile'}), ...
        array2table(cfg.weights,'VariableNames',{'RiseTime','SettlingTime', ...
        'DrawnEnergy','PeakDrawnPower','Overshoot','SteadyStateError'})];
end

function d = makeDesign(logWeights,cfg)
    q = 10.^logWeights;
    d = cell2struct(num2cell(q),cfg.weightNames,2);
    d.r_voltage = cfg.r_voltage;
    Q = diag(q(1:numel(cfg.stateScales))./cfg.stateScales.^2);
    R = cfg.r_voltage/cfg.Vmax^2;
    if cfg.isLQI
        [K,~,poles] = lqi(cfg.plant,Q,R);
        d.K_omega_LQI = K(1);
        d.K_current_LQI = K(2);
        d.K_integral_LQI = -K(3);
        d.Taw_LQI = 1/d.Kaw_LQI;
        d.K_LQI = K;
        d.Q_lqi = Q;
        d.R_lqi = R;
        assert(d.K_integral_LQI > 0,'Expected positive LQI integral gain.');
    else
        [K,~,poles] = lqr(cfg.A,cfg.B,Q,R);
        d.K_omega = K(1);
        d.K_current = K(2);
        d.Nbar_LQR = -1/(cfg.C*((cfg.A-cfg.B*K)\cfg.B));
        d.K_LQR = K;
        d.Q_lqr = Q;
        d.R_lqr = R;
        assert(isfinite(d.Nbar_LQR),'LQR reference gain is nonfinite.');
    end
    assert(all(isfinite(K)) && all(real(poles)<0),'The linear design is unstable.');
end

function [selected,history,coordinates] = searchWeights(input,cfg)
    width = numel(cfg.lower);
    grids = cell(1,width);
    [grids{:}] = ndgrid(cfg.gridAxes{:});
    grid = zeros(numel(grids{1}),width);
    for k = 1:width
        grid(:,k) = grids{k}(:);
    end
    coordinates = zeros(0,width);
    gainColumns = setdiff(cfg.gainNames,cfg.weightNames,'stable');
    gainValues = zeros(0,numel(gainColumns));
    metrics = repmat(failedMetrics(),0,1);
    sources = strings(0,1);
    failures = strings(0,1);

    for k = 1:size(grid,1)
        evaluate(grid(k,:),1,"Weight grid");
    end
    if all(strlength(failures) > 0)
        error('Every grid candidate failed in Simulink. First error: %s',failures(1));
    end
    stream = RandStream('mt19937ar','Seed',cfg.randomSeed);
    for k = 1:cfg.nRandom
        candidate = cfg.lower + rand(stream,1,width).*(cfg.upper-cfg.lower);
        evaluate(candidate,1,"Random search");
    end
    options = optimset('Display','off','MaxFunEvals',cfg.maxEvaluations, ...
        'MaxIter',cfg.maxEvaluations,'TolX',1e-3,'TolFun',1e-3);
    span = cfg.upper-cfg.lower;
    for profile = 1:numel(cfg.profileNames)
        [~,best] = min(arrayfun(@(m) designScore(m,cfg,profile),metrics));
        start = (coordinates(best,:)-cfg.lower)./span;
        start = min(max(start,0.02),0.94);
        fprintf('Refining %s profile...\n',cfg.profileNames(profile));
        source = cfg.profileNames(profile) + " refinement";
        fminsearch(@(x) evaluate(cfg.lower+x.*span,profile,source),start,options);
    end
    selected = zeros(numel(cfg.profileNames),1);
    for profile = 1:numel(cfg.profileNames)
        [~,selected(profile)] = min(arrayfun(@(m) designScore(m,cfg,profile),metrics));
    end

    history = [table((1:size(coordinates,1))',sources,'VariableNames',{'Trial','Source'}), ...
        array2table(10.^coordinates,'VariableNames',cfg.weightNames), ...
        array2table(gainValues,'VariableNames',gainColumns),struct2table(metrics), ...
        table(failures,'VariableNames',{'SimulationError'})];
    if ~cfg.isLQI
        history.IntegralBalanceError_V = [];
    end

    function score = evaluate(x,profile,source)
        if any(~isfinite(x))
            score = 1e12;
            return
        end
        if any(x < cfg.lower) || any(x > cfg.upper)
            score = 100 + sum((x-min(max(x,cfg.lower),cfg.upper)).^2);
            return
        end
        match = find(max(abs(coordinates-x),[],2)<1e-10,1);
        if ~isempty(match)
            score = designScore(metrics(match),cfg,profile);
            return
        end
        failure = "";
        gains = NaN(1,numel(gainColumns));
        try
            d = makeDesign(x,cfg);
            for j = 1:numel(gainColumns)
                gains(j) = d.(gainColumns{j});
            end
            m = simulateDesign(d,input,cfg);
        catch err
            if strcmp(err.identifier,'MATLAB:OperationTerminated'), rethrow(err); end
            m = failedMetrics();
            failure = string(err.message);
        end
        coordinates(end+1,:) = x;
        gainValues(end+1,:) = gains;
        metrics(end+1,1) = m;
        sources(end+1,1) = source;
        failures(end+1,1) = failure;
        score = designScore(m,cfg,profile);
        if mod(size(coordinates,1),25) == 0
            fprintf('  %d candidates tested\n',size(coordinates,1));
        end
    end
end

function [m,r] = simulateDesign(d,input,cfg)
    for k = 1:numel(cfg.gainNames)
        name = cfg.gainNames{k};
        input = input.setVariable(name,d.(name));
    end
    out = sim(input);
    assert(any(strcmp(who(out),'logsout')),'Missing logsout in the tuning model.');
    names = {'omega','voltage','current'};
    if cfg.isLQI
        names{end+1} = 'integral_voltage';
    end
    endTime = cfg.stepTime+cfg.horizon;
    time = cell(size(names));
    data = cell(size(names));
    for k = 1:numel(names)
        [time{k},data{k}] = signalData(out.logsout,names{k});
        assert(time{k}(1)<=cfg.stepTime && time{k}(end)>=endTime-1e-9, ...
            'The %s log must cover the full test window.',names{k});
    end
    assert(~any(abs(data{1}(time{1}<cfg.stepTime-1e-6))>0.01*cfg.target), ...
        'Motor moves before the commanded step.');
    loggedTime = vertcat(time{:});
    t = unique([cfg.stepTime; loggedTime; endTime; endTime-cfg.tailWindow]);
    t = t(t>=cfg.stepTime & t<=endTime);
    for k = 1:numel(names)
        r.(names{k}) = interp1(time{k},data{k},t,'linear','extrap');
    end
    r.t = t-cfg.stepTime;
    r.power = r.voltage.*r.current;
    r.integralBalanceError = checkControlLaw(d,r,cfg);
    m = responseMetrics(r,cfg);
end

function integralResidual = checkControlLaw(d,r,cfg)
    integralResidual = NaN;
    if cfg.isLQI
        currentBound = (max(abs(r.voltage))+cfg.backEMF*max(abs(r.omega)))/cfg.resistance;
        assert(max(abs(r.current)) <= 1.05*currentBound+1e-5, ...
            'Check Demux output order: 2=omega, 3=current.');
        request = r.integral_voltage-d.K_omega_LQI*r.omega-d.K_current_LQI*r.current;
        integralRate = d.K_integral_LQI*(cfg.target-r.omega) + ...
            d.Kaw_LQI*(r.voltage-request);
        expectedIntegral = r.integral_voltage(1)+cumtrapz(r.t,integralRate);
        integralResidual = max(abs(r.integral_voltage-expectedIntegral));
        assert(abs(r.integral_voltage(1))<1e-5,'Set the LQI integrator initial value to zero.');
        assert(integralResidual<0.02+0.01*max(abs(r.integral_voltage)), ...
            'The logged LQI integral state does not match the anti-windup law.');
    else
        request = d.Nbar_LQR*cfg.target-d.K_omega*r.omega-d.K_current*r.current;
    end
    expected = min(max(request,cfg.Vmin),cfg.Vmax);
    afterEvent = r.t>0.001;
    assert(max(abs(r.voltage(afterEvent)-expected(afterEvent)))<max(0.02,0.005*cfg.Vmax), ...
        'Logged voltage does not match the saturated controller law.');
end

function m = responseMetrics(r,cfg)
    t = r.t;
    omega = r.omega;
    err = cfg.target-omega;
    power = r.power;
    drawnPower = max(power,0);
    S = stepinfo(omega,t,cfg.target,0,'SettlingTimeThreshold',0.02);
    m = failedMetrics();
    m.RiseTime_s = S.RiseTime;
    lastOutside = find(abs(err)>0.02*cfg.target,1,'last');
    settling = Inf;
    if isempty(lastOutside)
        settling = 0;
    elseif lastOutside<numel(t)
        settling = t(lastOutside+1);
    end
    m.SettlingTime_s = settling;
    m.Overshoot_pct = 100*max(0,max(omega)-cfg.target)/cfg.target;
    tail = t>=cfg.horizon-cfg.tailWindow;
    m.SSE_pct = 100*abs(trapz(t(tail),err(tail))/cfg.tailWindow)/cfg.target;
    m.TailMaxError_pct = 100*max(abs(err(tail)))/cfg.target;
    m.EnergyDrawn_J = trapz(t,drawnPower);
    m.NetEnergy_J = trapz(t,power);
    m.AverageDrawnPower_W = m.EnergyDrawn_J/cfg.horizon;
    m.PeakPower_W = max(drawnPower);
    m.PeakCurrent_A = max(abs(r.current));
    if isfinite(settling)
        m.EnergyToSettle_J = interp1(t,cumtrapz(t,drawnPower),settling);
    end
    m.IntegralBalanceError_V = r.integralBalanceError;
    m.MeetsGoals = isfinite(m.RiseTime_s) && isfinite(settling) && ...
        m.RiseTime_s<=cfg.maxRise && settling<=cfg.maxSettling && ...
        settling<=cfg.horizon-cfg.holdTime && m.Overshoot_pct<=cfg.maxOvershoot && ...
        m.TailMaxError_pct<=cfg.maxTailError;
end

function m = failedMetrics()
    m = struct('RiseTime_s',Inf,'SettlingTime_s',Inf,'Overshoot_pct',Inf, ...
        'SSE_pct',Inf,'TailMaxError_pct',Inf,'EnergyDrawn_J',Inf, ...
        'NetEnergy_J',Inf,'AverageDrawnPower_W',Inf,'PeakPower_W',Inf, ...
        'PeakCurrent_A',Inf,'EnergyToSettle_J',NaN,'IntegralBalanceError_V',NaN,'MeetsGoals',false);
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

function settings = settingsTable(motor,cfg,holdVoltage)
    grid = string(strjoin(cellfun(@(axis) sprintf('%g ',10.^axis), ...
        cfg.gridAxes,'UniformOutput',false),'; '));
    settings = table(string(motor.name),cfg.Vmax,cfg.target*60/(2*pi),holdVoltage, ...
        cfg.stepTime,cfg.horizon,cfg.maxRise,cfg.maxSettling,cfg.maxOvershoot, ...
        cfg.maxTailError,cfg.tailWindow,cfg.holdTime,cfg.energyScale,cfg.powerScale, ...
        string(strjoin(cfg.weightNames,', ')),grid,cfg.r_voltage,cfg.nRandom, ...
        cfg.randomSeed,cfg.maxEvaluations,cfg.profileNames(cfg.selectedProfile), ...
        'VariableNames',{'Motor','SupplyLimit_V','TargetSpeed_rpm','NominalHoldVoltage_V', ...
        'StepTime_s','EnergyWindow_s','MaxRiseTime_s','MaxSettlingTime_s', ...
        'MaxOvershoot_pct','MaxTailError_pct','TailWindow_s','SettlingHold_s', ...
        'EnergyScale_J','PeakPowerScale_W','TunedParameters','GridValues', ...
        'VoltageWeight','RandomTrials','RandomSeed','RefinementBudgetPerProfile','SelectedProfile'});
end

function writeTuningFiles(folder,controller,results)
    for k = 1:numel(results)
        result = results(k);
        file = fullfile(folder,sprintf('%s tuning results - %gv.xlsx',controller,result.Gains.Vmax));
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

function plotComparison(result,target,controller)
    figure('Name',result.Motor + " " + controller + " tuning");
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
