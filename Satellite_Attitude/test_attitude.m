function results = test_attitude(engine,cfg)
%TEST_ATTITUDE Compare wheel controllers with a shared spacecraft controller.
%   results = test_attitude('selftest');  % physics checks, no model required
%   results = test_attitude('reference'); % MATLAB verification implementation
%   results = test_attitude;              % YOUR hand-built Simulink model
%   results = test_attitude('simulink',cfg);
%
% Default suite: a simultaneous step on all four wheels, then separate
% 10-degree X/Y/Z attitude maneuvers, repeated for PID/LQR/LQI (12 runs).
% This evaluates specified candidates; it does not optimize or prove a best
% possible controller. Raw traces, configurations and gain sources are saved.

    if nargin<1 || isempty(engine), engine = 'simulink'; end
    engine = lower(char(engine));
    addpath(fileparts(mfilename('fullpath')));
    if strcmp(engine,'selftest')
        results = physicsChecks();
        return;
    end
    assert(any(strcmp(engine,{'simulink','reference'})), ...
        'Use simulink, reference or selftest.');
    if nargin<2 || isempty(cfg), cfg = attitude_setup(); end
    if strcmp(engine,'simulink')
        assert(isfile(cfg.modelFile), ...
            'Build %s using BUILD_MODEL.md first, or run test_attitude(''reference'').',cfg.modelFile);
        load_system(cfg.modelFile);
    end

    runFolder = '';
    if cfg.SaveResults
        stamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
        runFolder = fullfile(cfg.folder,'Results',[stamp '_' engine]);
        if ~isfolder(runFolder), mkdir(runFolder); end
    end
    runs = {}; wheelRows = {}; attitudeRows = {}; motorRows = {};
    for c = 1:numel(cfg.controllersToTest)
        controller = cfg.controllersToTest{c};
        for caseIndex = 0:size(cfg.AttitudeCases_deg,1)
            runCfg = cfg;
            if caseIndex==0
                scenario = 'wheel_step'; caseName = 'WheelStep';
            else
                scenario = 'attitude_step';
                runCfg.TargetRotation_deg = cfg.AttitudeCases_deg(caseIndex,:)';
                caseName = sprintf('Attitude%d',caseIndex);
            end
            [runCfg,P,Outer] = attitude_setup(controller,scenario,runCfg);
            fprintf('\n%s | %s | %s | %s\n',engine,controller,caseName, ...
                sourceLabel(runCfg,controller));
            if strcmp(engine,'simulink')
                input = Simulink.SimulationInput(runCfg.modelName);
                input = input.setVariable('cfg',runCfg);
                input = input.setVariable('P',P);
                input = input.setVariable('Outer',Outer);
                % Run settings only. No block creation, edits or rewiring.
                input = input.setModelParameter('StopTime',num2str(runCfg.StopTime,16), ...
                    'SolverType','Variable-step','Solver','ode15s', ...
                    'MaxStep',num2str(runCfg.MaxStep,16), ...
                    'RelTol',num2str(runCfg.RelTol,16),'AbsTol',num2str(runCfg.AbsTol,16), ...
                    'SignalLogging','on','SignalLoggingName','logsout', ...
                    'DatasetSignalFormat','timeseries', ...
                    'ReturnWorkspaceOutputs','on');
                out = sim(input);
                r = readModelOutput(out,runCfg);
            else
                r = referenceSimulation(runCfg);
            end
            r.spin_down_active = r.time>=r.spin_down_time;
            r.Controller = controller;
            r.Case = caseName;
            r.Engine = engine;
            r.cfg = runCfg;
            [r,checks] = inspectRun(r,runCfg);
            if strcmp(scenario,'wheel_step')
                rows = wheelMetrics(r,runCfg,checks);
                wheelRows{end+1} = rows; %#ok<AGROW>
                disp(rows(:,{'Controller','Wheel','RiseTime_s', ...
                    'SettlingTime_s','Overshoot_pct','DrawnEnergy_J'}));
            else
                [a,m] = attitudeMetrics(r,runCfg,checks);
                r.PointingSettled_s = a.PointingSettled_s;
                r.ManeuverCompletion_s = a.ManeuverCompletion_s;
                attitudeRows{end+1} = a; motorRows{end+1} = m; %#ok<AGROW>
                disp(a(:,{'Controller','Case','PointingSettled_s','ManeuverCompletion_s', ...
                    'FinalMaxWheelSpeed_rpm','TotalDrawnEnergy_J','MeetsGoals'}));
            end
            if ~checks.PhysicsOK
                warning('Attitude:PhysicsCheck', ...
                    '%s/%s: inspect momentum or quaternion drift before trusting the comparison.',controller,caseName);
            end
            if cfg.SaveResults
                writetable(traceTable(r),fullfile(runFolder,[caseName '_' controller '_trace.csv']));
            end
            runs{end+1} = r; %#ok<AGROW>
        end
    end

    results.Engine = engine;
    results.WheelStepMetrics = vertcat(wheelRows{:});
    results.AttitudeMetrics = vertcat(attitudeRows{:});
    results.MotorManeuverMetrics = vertcat(motorRows{:});
    results.Runs = runs;
    results.Folder = runFolder;
    if cfg.SaveResults
        writetable(results.WheelStepMetrics,fullfile(runFolder,'wheel_step_metrics.csv'));
        writetable(results.AttitudeMetrics,fullfile(runFolder,'attitude_metrics.csv'));
        writetable(results.MotorManeuverMetrics,fullfile(runFolder,'motor_maneuver_metrics.csv'));
        if cfg.ExportExcel
            file = fullfile(runFolder,'comparison.xlsx');
            writetable(results.WheelStepMetrics,file,'Sheet','Wheel Steps');
            writetable(results.AttitudeMetrics,file,'Sheet','Attitude');
            writetable(results.MotorManeuverMetrics,file,'Sheet','Motors in Maneuvers');
        end
        save(fullfile(runFolder,'all_results.mat'),'results','cfg','-v7.3');
    end
    if cfg.MakePlots, plotResults(results,cfg); end
    fprintf('\nEnergy is measured at motor terminals; driver losses are excluded.\n');
    fprintf('Reference engine results are MATLAB results, not Simulink validation.\n');
    if cfg.SaveResults, fprintf('Results: %s\n',runFolder); end
end

%% Read the common vector logs from the model you built
function r = readModelOutput(out,cfg)
    assert(any(strcmp(who(out),'logsout')), ...
        'Missing logsout: enable signal logging and Single simulation output.');
    names = {'q','q_ref','body_rate','wheel_speed','wheel_reference', ...
        'current','voltage','requested_voltage','pid_integral_voltage', ...
        'pid_filtered_speed','lqi_integral_voltage','energy_drawn'};
    widths = [4 4 3 4 4 4 4 4 4 4 4 4];
    data = cell(size(names)); times = data;
    t = [0;cfg.StepTime;cfg.StopTime; ...
        cfg.StopTime-cfg.metrics.WheelTail_s;cfg.StopTime-cfg.metrics.AttitudeTail_s];
    for k=1:numel(names)
        [times{k},data{k}] = signalData(out.logsout,names{k},widths(k));
        assert(times{k}(1)<=1e-9 && times{k}(end)>=cfg.StopTime-1e-9, ...
            'Log the entire run for %s; remove logging point limits.',names{k});
        t = [t;times{k}]; %#ok<AGROW>
    end
    t = unique(t(t>=0 & t<=cfg.StopTime));
    r.time = t;
    r.spin_down_time = attitude_spin_down_time(out.logsout);
    for k=1:numel(names)
        method = 'linear';
        if strcmp(names{k},'q_ref') || ...
                (strcmp(names{k},'wheel_reference') && ~cfg.UseAttitude)
            method = 'previous';
        end
        r.(names{k}) = interp1(times{k},data{k},t,method,'extrap');
    end
end

function [t,y] = signalData(logs,name,width)
    assert(isa(logs,'Simulink.SimulationData.Dataset'),'Use Dataset format for logsout.');
    assert(any(strcmp(logs.getElementNames,name)), ...
        'Missing signal "%s". Name/log its vector wire as described in BUILD_MODEL.md.',name);
    element = logs.getElement(name);
    assert(isa(element.Values,'timeseries'),'Log %s as a numeric timeseries.',name);
    t = double(element.Values.Time(:)); y = double(element.Values.Data);
    % Vector logs are normally time-first. Matrix/column-vector logs can
    % store time last; move that dimension first before flattening channels.
    if ~element.Values.IsTimeFirst
        n=ndims(y); y=permute(y,[n,1:n-1]);
    end
    assert(numel(t)>=2,'Signal %s must contain at least two samples.',name);
    assert(size(y,1)==numel(t), ...
        'Cannot identify the time dimension for %s; log a numeric vector.',name);
    y = reshape(y,numel(t),[]);
    assert(size(y,2)==width,'Signal %s must have width %d.',name,width);
    assert(all(isfinite(t)) && all(isfinite(y(:))),'Nonfinite values in %s.',name);
    [t,keep] = unique(t,'last'); y = y(keep,:);
end

%% Cross-check controller equations, voltage, quaternion and angular momentum
function [r,c] = inspectRun(r,cfg)
    P = cfg.P; t = r.time;
    assert(all(diff(t)>0) && size(r.wheel_speed,2)==4);
    assert(max(abs(r.voltage(:)))<=cfg.Vmax+1e-6,'Voltage exceeds configured limits.');
    clippedRaw = min(max(r.requested_voltage,cfg.Vmin),cfg.Vmax);
    active = abs(t-cfg.StepTime)>2*cfg.MaxStep;
    saturationError = max(abs(r.voltage(active,:)-clippedRaw(active,:)),[],'all');
    assert(saturationError<max(0.002,0.005*cfg.Vmax), ...
        'Logged voltage is not the saturated requested_voltage signal.');
    expected = expectedVoltage(r,cfg);
    c.ControllerLawChecked = ~isempty(expected);
    c.ControllerLawError_V = NaN;
    if c.ControllerLawChecked
        c.ControllerLawError_V = max(abs(r.requested_voltage(active,:)-expected(active,:)),[],'all');
        assert(c.ControllerLawError_V<max(0.002,0.005*cfg.Vmax), ...
            'Controller law mismatch. Check cfg gains, state order, signs, PID derivative, and logged wires.');
    end
    assert(min(diff(r.energy_drawn),[],'all')>=-1e-8, ...
        'energy_drawn should integrate max(voltage*current,0), starting at zero.');
    assert(max(abs(r.energy_drawn(1,:)))<1e-8,'Reset energy Integrators to zero.');
    r.power = r.voltage.*r.current;
    r.drawn_power = max(r.power,0);
    r.total_drawn_power = sum(r.drawn_power,2);
    expectedEnergy_J = cumtrapz(t, r.drawn_power);
    maxError_J = max(abs(r.energy_drawn - expectedEnergy_J), [], 1);
    tolerance_J = 1e-6 + 0.001 * expectedEnergy_J(end,:);

    assert(all(maxError_J <= tolerance_J), ...
        'Logged energy_drawn disagrees with integrated motor power.');
    r.total_drawn_energy = sum(r.energy_drawn,2);
    q = r.q./vecnorm(r.q,2,2);
    hbody = (P.J_locked*r.body_rate')'+(P.G*(r.wheel_speed.*P.Jwheel')')';
    r.H_inertial = rotateRows(q,hbody);
    torqueI = rotateRows(q,repmat(cfg.tauExternal',numel(t),1));
    impulse = cumtrapz(t,torqueI);
    r.momentum_residual = r.H_inertial-r.H_inertial(1,:)-impulse;
    c.MaxMomentumResidual_Nms = max(vecnorm(r.momentum_residual,2,2));
    scale = max([1e-12;norm(r.H_inertial(1,:));vecnorm(hbody,2,2); ...
        vecnorm((P.J_locked*r.body_rate')',2,2); ...
        vecnorm((P.G*(r.wheel_speed.*P.Jwheel')')',2,2);vecnorm(impulse,2,2)]);
    c.RelativeMomentumResidual = c.MaxMomentumResidual_Nms/scale;
    c.MaxQuaternionNormError = max(abs(vecnorm(r.q,2,2)-1));
    c.PhysicsOK = c.RelativeMomentumResidual<cfg.metrics.MaxMomentumRelative && ...
        c.MaxQuaternionNormError<cfg.metrics.MaxQuaternionNormError;
    predictedRef = repmat(cfg.qTarget',sum(t>cfg.StepTime),1);

    beforeStep = t < cfg.StepTime - 1e-8;
    qInitial = cfg.initial.q(:);
    qInitial = qInitial / norm(qInitial);

    qBefore = qnormRows(r.q_ref(beforeStep,:));
    assert(all(abs(qBefore * qInitial) > 1 - 1e-8), ...
        'Attitude reference changed before the step.');

    if ~cfg.UseAttitude
        assert(all(abs(r.wheel_reference(beforeStep,:)) < 1e-6, 'all'), ...
        'Wheel-speed reference changed before the step.');
end

    assert(all(abs(sum(qnormRows(r.q_ref(t>cfg.StepTime,:)).*predictedRef,2))>1-1e-8), ...
        'q_ref does not match the selected attitude command. Check the reference source.');
    if ~cfg.UseAttitude
        assert(max(abs(r.wheel_reference(t>cfg.StepTime,:)-cfg.WheelStepReference'),[],'all')<1e-6, ...
            'Wheel-step reference does not match cfg.WheelStepReference.');
    end
    r.checks = c;
    end

function raw = expectedVoltage(r,cfg)
    w = r.wheel_speed; i = r.current; ref = r.wheel_reference;
    switch upper(cfg.ControllerName)
        case 'PID'
            g = cfg.gains.PID;
            raw = g.Ff*ref+g.Kp*(g.b*ref-w)+r.pid_integral_voltage ...
                -g.Kd*g.N*(w-r.pid_filtered_speed);
        case 'LQR'
            g = cfg.gains.LQR;
            raw = g.Nbar*ref-g.K_omega*w-g.K_current*i;
        case 'LQI'
            g = cfg.gains.LQI;
            raw = r.lqi_integral_voltage-g.K_omega*w-g.K_current*i;
        otherwise
            raw = []; % Add a law here when validating a new custom controller.
    end
end

%% Per-wheel step metrics: standard step definitions have a fixed target
function rows = wheelMetrics(r,cfg,c)
    rows = table;
    select = r.time>=cfg.StepTime;
    t = r.time(select)-cfg.StepTime;
    for j=1:4
        y = r.wheel_speed(select,j);
        final = cfg.WheelStepReference(j);
        initial = cfg.initial.motor(2,j);
        band = max(cfg.metrics.WheelAbsBand_rad_s, ...
            cfg.metrics.SettlingFraction*abs(final-initial));
        s = stepMetrics(t,y,initial,final,band,cfg.metrics.WheelHold_s);
        tail = t>=t(end)-cfg.metrics.WheelTail_s;
        finalError = timeMean(t(tail),final-y(tail));
        energy = r.energy_drawn(select,j)-r.energy_drawn(find(select,1),j);
        energySettle = NaN;
        if isfinite(s.SettlingTime_s), energySettle = interp1(t,energy,s.SettlingTime_s); end
        power = r.power(select,j); drawn = r.drawn_power(select,j);
        row = table(string(r.Controller),string(r.Engine),j, ...
            string(sourceLabel(cfg,r.Controller)),s.RiseTime_s,s.SettlingTime_s, ...
            s.Overshoot_pct,finalError,max(abs(final-y(tail))),energy(end), ...
            trapz(t,power),energySettle,timeMean(t,drawn),max(drawn), ...
            max(abs(r.current(select,j))),max(abs(r.voltage(select,j))), ...
            c.RelativeMomentumResidual,c.MaxQuaternionNormError, ...
            'VariableNames',{'Controller','Engine','Wheel','GainSource','RiseTime_s', ...
            'SettlingTime_s','Overshoot_pct','FinalError_rad_s','TailMaxError_rad_s', ...
            'DrawnEnergy_J','NetTerminalEnergy_J','EnergyToSettle_J', ...
            'MeanDrawnPower_W','PeakDrawnPower_W','PeakAbsCurrent_A','PeakAbsVoltage_V', ...
            'RelativeMomentumResidual','MaxQuaternionNormError'});
        rows = appendRow(rows,row);
    end
end

%% Attitude metrics and motor metrics during a moving-reference maneuver
function [a,m] = attitudeMetrics(r,cfg,c)
    q = qnormRows(r.q); ref = qnormRows(r.q_ref);
    errorQ = quatRows(conjugateRows(ref),q);
    errorQ(errorQ(:,1)<0,:) = -errorQ(errorQ(:,1)<0,:);
    angleError = 2*atan2(vecnorm(errorQ(:,2:4),2,2),errorQ(:,1))*180/pi;
    [projection,crossAxis] = rotationCoordinates(q,cfg);
    select = r.time>=cfg.StepTime;
    t = r.time(select)-cfg.StepTime;
    bodyRate = vecnorm(r.body_rate(select,:),2,2)*180/pi;
    band = cfg.spinDown.PointingAngleBand_deg;
    s = stepMetrics(t,projection(select),0,norm(cfg.TargetRotation_deg), ...
        band,cfg.metrics.AttitudeHold_s);
    % Settling requires both FULL quaternion pointing error and low body rate.
    good = angleError(select)<=band & bodyRate<=cfg.metrics.BodyRateBand_deg_s;
    s.SettlingTime_s = settlingTime(t,good,cfg.metrics.AttitudeHold_s);
    [pointing,completion,finalWheel] = attitude_maneuver_metrics(r.time,angleError, ...
        vecnorm(r.body_rate,2,2)*180/pi,r.wheel_speed,r.spin_down_time,cfg);
    tail = t>=t(end)-cfg.metrics.AttitudeTail_s;
    errorAfter = angleError(select);
    energy = r.total_drawn_energy(select)-r.total_drawn_energy(find(select,1));
    power = r.total_drawn_power(select);
    refLimit = timeMean(t,double(any(abs(r.wheel_reference(select,:))>= ...
        cfg.referenceSpeedLimit*(1-1e-5),2)))*100;
    meets = c.PhysicsOK && c.ControllerLawChecked && ...
        isfinite(completion) && completion<=cfg.goals.AttitudeSettling_s && ...
        s.Overshoot_pct<=cfg.goals.AttitudeOvershoot_pct && ...
        max(errorAfter(tail))<=cfg.goals.AttitudeTailError_deg && refLimit<0.01;
    energyToComplete = interp1(t,energy,completion);
    a = table(string(r.Controller),string(r.Case),string(r.Engine), ...
        string(sourceLabel(cfg,r.Controller)),cfg.TargetRotation_deg(1), ...
        cfg.TargetRotation_deg(2),cfg.TargetRotation_deg(3),s.RiseTime_s, ...
        s.SettlingTime_s,pointing,completion,finalWheel,energyToComplete, ...
        s.Overshoot_pct,errorAfter(end),max(errorAfter(tail)), ...
        max(crossAxis(select)),max(bodyRate),energy(end), ...
        trapz(t,sum(r.power(select,:),2)),max(power),timeMean(t,power), ...
        c.MaxMomentumResidual_Nms,c.RelativeMomentumResidual, ...
        c.MaxQuaternionNormError,c.ControllerLawError_V,refLimit,meets, ...
        'VariableNames',{'Controller','Case','Engine','GainSource','CommandX_deg', ...
        'CommandY_deg','CommandZ_deg','RiseTime_s','SettlingTime_s', ...
        'PointingSettled_s','ManeuverCompletion_s','FinalMaxWheelSpeed_rpm', ...
        'EnergyToComplete_J','Overshoot_pct', ...
        'FinalAttitudeError_deg','TailMaxAttitudeError_deg','PeakCrossAxisAngle_deg', ...
        'PeakBodyRate_deg_s','TotalDrawnEnergy_J','NetTerminalEnergy_J', ...
        'PeakTotalDrawnPower_W','MeanTotalDrawnPower_W','MaxMomentumResidual_Nms', ...
        'RelativeMomentumResidual','MaxQuaternionNormError','ControllerLawError_V', ...
        'ReferenceLimitDuty_pct','MeetsGoals'});
    m = table;
    for j=1:4
        err = r.wheel_reference(select,j)-r.wheel_speed(select,j);
        e = r.energy_drawn(select,j)-r.energy_drawn(find(select,1),j);
        energyToSettle = NaN;
        if isfinite(s.SettlingTime_s), energyToSettle = interp1(t,e,s.SettlingTime_s); end
        row = table(string(r.Controller),string(r.Case),string(r.Engine),j, ...
            sqrt(timeMean(t,err.^2)),trapz(t,abs(err)),timeMean(t(tail),err(tail)), ...
            max(abs(r.wheel_speed(select,j))),max(abs(r.current(select,j))), ...
            max(abs(r.voltage(select,j))),max(r.drawn_power(select,j)), ...
            timeMean(t,r.drawn_power(select,j)),e(end),trapz(t,r.power(select,j)), ...
            energyToSettle,interp1(t,e,completion), ...
            100*timeMean(t,double(abs(r.voltage(select,j))>=cfg.Vmax*(1-1e-5))), ...
            'VariableNames',{'Controller','Case','Engine','Wheel', ...
            'TrackingRMSE_rad_s','TrackingIAE_rad','TailMeanTrackingError_rad_s', ...
            'PeakAbsSpeed_rad_s','PeakAbsCurrent_A','PeakAbsVoltage_V', ...
            'PeakDrawnPower_W','MeanDrawnPower_W','DrawnEnergy_J','NetTerminalEnergy_J', ...
            'EnergyToAttitudeSettle_J','EnergyToComplete_J','VoltageSaturationDuty_pct'});
        m = appendRow(m,row);
    end
end

function s = stepMetrics(t,y,initial,final,band,holdTime)
    change = final-initial;
    s.RiseTime_s = NaN; s.Overshoot_pct = NaN;
    s.SettlingTime_s = settlingTime(t,abs(y-final)<=band,holdTime);
    if abs(change)<=1e-12, return; end
    progress = (y-initial)/change;
    s.RiseTime_s = crossing(t,progress,0.9)-crossing(t,progress,0.1);
    s.Overshoot_pct = 100*max(0,max(sign(change)*(y-final)))/abs(change);
end

function value = crossing(t,y,level)
    k = find(y>=level,1);
    if isempty(k), value = NaN;
    elseif k==1, value = t(1);
    else, value = t(k-1)+(level-y(k-1))*(t(k)-t(k-1))/(y(k)-y(k-1)); end
end

function value = settlingTime(t,inside,holdTime)
    lastOutside = find(~inside,1,'last');
    value = NaN;
    if isempty(lastOutside), candidate = t(1);
    elseif lastOutside==numel(t), return;
    else, candidate = t(lastOutside+1); end
    if t(end)-candidate>=holdTime, value = candidate; end
end

%% MATLAB reference implementation: same plant/controller laws, no Simulink
function r = referenceSimulation(cfg)
    idx.q=1:4; idx.body=5:7; idx.wheel=8:11; idx.current=12:15;
    idx.ref=16:19; idx.pidI=20:23; idx.filter=24:27; idx.lqiI=28:31; idx.energy=32:35;
    x0 = [cfg.initial.q/norm(cfg.initial.q);cfg.initial.bodyRate; ...
        cfg.initial.motor(2,:)';cfg.initial.motor(3,:)';zeros(20,1)];
    options = odeset('RelTol',cfg.RelTol,'AbsTol',cfg.AbsTol,'MaxStep',cfg.MaxStep);
    pre = ode15s(@(time,state) referenceRHS(time,state,cfg,idx,false,false), ...
        [0 cfg.StepTime],x0,options);
    step = ode15s(@(time,state) referenceRHS(time,state,cfg,idx,true,false), ...
        [cfg.StepTime cfg.StopTime],pre.y(:,end),options);
    % Replay from the sampled pointing transition with spin-down enabled.
    spinDownTime = referenceSpinDownTime(step,cfg,idx);
    stop = min(spinDownTime,cfg.StopTime);
    [tPre,xPre] = referenceSamples(pre,0,cfg.StepTime,cfg);
    [tStep,xStep] = referenceSamples(step,cfg.StepTime,stop,cfg);
    t = [tPre;tStep(2:end)];
    X = [xPre;xStep(2:end,:)];

    if spinDownTime<cfg.StopTime
        down = ode15s(@(time,state) referenceRHS(time,state,cfg,idx,true,true), ...
            [stop cfg.StopTime],xStep(end,:)',options);
        [tDown,xDown] = referenceSamples(down,stop,cfg.StopTime,cfg);
        t = [t;tDown(2:end)];
        X = [X;xDown(2:end,:)];
    end

    r.spin_down_time=spinDownTime;
    r.time=t; r.q=X(:,idx.q); r.body_rate=X(:,idx.body);
    r.wheel_speed=X(:,idx.wheel); r.current=X(:,idx.current);
    r.pid_integral_voltage=X(:,idx.pidI); r.pid_filtered_speed=X(:,idx.filter);
    r.lqi_integral_voltage=X(:,idx.lqiI); r.energy_drawn=X(:,idx.energy);
    r.q_ref=zeros(numel(t),4); r.wheel_reference=zeros(numel(t),4);
    r.voltage=zeros(numel(t),4); r.requested_voltage=zeros(numel(t),4);
    for k=1:numel(t)
        [ref,qref]=references(X(k,:)',cfg,idx,t(k)>=cfg.StepTime);
        [raw,v]=innerControllers(ref,X(k,idx.wheel)',X(k,idx.current)', ...
            X(k,idx.pidI)',X(k,idx.filter)',X(k,idx.lqiI)',cfg);
        r.q_ref(k,:)=qref'; r.wheel_reference(k,:)=ref';
        r.requested_voltage(k,:)=raw'; r.voltage(k,:)=v';
    end
end

function trigger = referenceSpinDownTime(solution,cfg,idx)
    trigger = Inf;
    if ~cfg.UseAttitude, return; end
    period = cfg.spinDown.SampleTime_s;
    ticks = (ceil(cfg.StepTime/period):floor(cfg.StopTime/period))*period;
    if isempty(ticks), return; end
    states = deval(solution,ticks);
    insideSince = -1;
    active = false;
    for k=1:numel(ticks)
        [insideSince,active] = attitude_spin_down_step(ticks(k),states(idx.q,k), ...
            cfg.qTarget,states(idx.body,k),cfg.spinDown.PointingSettings,insideSince,active);
        if active
            trigger = ticks(k);
            return
        end
    end
end

function [t,X] = referenceSamples(solution,start,stop,cfg)
    regular = linspace(start,stop,max(2,ceil((stop-start)/0.02)+1));
    solverTimes = solution.x(solution.x>start & solution.x<stop);
    boundaries = cfg.StopTime-[cfg.metrics.WheelTail_s cfg.metrics.AttitudeTail_s];
    boundaries = boundaries(boundaries>start & boundaries<stop);
    t = unique([regular,solverTimes,boundaries])';
    X = deval(solution,t)';
end

function dx = referenceRHS(~,x,cfg,idx,after,spinDown)
    [ref,qref]=references(x,cfg,idx,after);
    w=x(idx.wheel); i=x(idx.current);
    [raw,v,rawPID,rawLQI]=innerControllers(ref,w,i,x(idx.pidI), ...
        x(idx.filter),x(idx.lqiI),cfg); %#ok<ASGLU>
    [qd,bd,alpha]=attitude_dynamics(x(idx.q),x(idx.body),w,i,cfg.tauExternal,cfg.P);
    torque=outerTorque(qref,x(idx.q),x(idx.body),cfg.Outer);
    rd=(-cfg.P.Gpinv*torque)./cfg.P.Jwheel;
    if spinDown
        rd = rd+cfg.spinDown.ReferenceDecay*x(idx.ref);
    end
    rd((x(idx.ref)>=cfg.referenceSpeedLimit & rd>0) | ...
        (x(idx.ref)<=-cfg.referenceSpeedLimit & rd<0))=0;
    g=cfg.gains.PID; h=cfg.gains.LQI;
    dx=zeros(35,1); dx(idx.q)=qd; dx(idx.body)=bd;
    dx(idx.wheel)=(cfg.P.Kt.*i-cfg.P.damping.*w)./cfg.P.Jwheel-alpha;
    dx(idx.current)=(v-cfg.P.R.*i-cfg.P.Kb.*w)./cfg.P.L;
    dx(idx.ref)=rd;
    dx(idx.pidI)=g.Ki*(ref-w)+g.Kaw*(v-rawPID);
    dx(idx.filter)=g.N*(w-x(idx.filter));
    dx(idx.lqiI)=h.K_integral*(ref-w)+h.Kaw*(v-rawLQI);
    dx(idx.energy)=max(v.*i,0);
end

function [ref,qref] = references(x,cfg,idx,after)
    qref=cfg.initial.q/norm(cfg.initial.q);
    if after, qref=cfg.qTarget; end
    if cfg.UseAttitude
        ref=min(max(x(idx.ref),-cfg.referenceSpeedLimit),cfg.referenceSpeedLimit);
    else
        ref=zeros(4,1);
        if after, ref=cfg.WheelStepReference; end
    end
end

function [raw,v,pid,lqiRaw] = innerControllers(ref,w,i,I,f,z,cfg)
    g=cfg.gains.PID; h=cfg.gains.LQR; k=cfg.gains.LQI;
    pid=g.Ff*ref+g.Kp*(g.b*ref-w)+I-g.Kd*g.N*(w-f);
    lqrRaw=h.Nbar*ref-h.K_omega*w-h.K_current*i;
    lqiRaw=z-k.K_omega*w-k.K_current*i;
    switch cfg.ControllerID
        case 1, raw=pid;
        case 2, raw=lqrRaw;
        case 3, raw=lqiRaw;
        otherwise, error('Add the custom law to the reference engine to use this controller.');
    end
    v=min(max(raw,cfg.Vmin),cfg.Vmax);
end

function torque = outerTorque(qref,q,omega,Outer)
    q=q/norm(q); qref=qref/norm(qref);
    e=quatRows([qref(1),-qref(2:4)'],q');
    if e(1)<0, e=-e; end
    torque=-Outer.Kp*(2*e(2:4)')-Outer.Kd*omega;
    torque=min(max(torque,-Outer.torqueMax),Outer.torqueMax);
end

%% Tables and plots
function trace = traceTable(r)
    trace=table(r.time,r.spin_down_active,'VariableNames',{'Time_s','SpinDownActive'});
    for j=1:4
        trace.(sprintf('Q%d',j-1))=r.q(:,j);
        trace.(sprintf('Qref%d',j-1))=r.q_ref(:,j);
        trace.(sprintf('Wheel%d_rad_s',j))=r.wheel_speed(:,j);
        trace.(sprintf('Reference%d_rad_s',j))=r.wheel_reference(:,j);
        trace.(sprintf('Current%d_A',j))=r.current(:,j);
        trace.(sprintf('Voltage%d_V',j))=r.voltage(:,j);
        trace.(sprintf('Power%d_W',j))=r.power(:,j);
        trace.(sprintf('DrawnEnergy%d_J',j))=r.energy_drawn(:,j);
    end
    for j=1:3, trace.(sprintf('BodyRate%d_rad_s',j))=r.body_rate(:,j); end
    trace.TotalDrawnPower_W=r.total_drawn_power;
    trace.TotalDrawnEnergy_J=r.total_drawn_energy;
    trace.MomentumError_Nms=vecnorm(r.momentum_residual,2,2);
end

function plotResults(results,cfg)
    visible='off'; if cfg.ShowSummaryFigures, visible='on'; end
    cases=unique(cellfun(@(r) r.Case,results.Runs,'UniformOutput',false),'stable');
    for k=1:numel(cases)
        fig=figure('Name',[results.Engine ' | ' cases{k}], ...
            'Visible',visible,'Position',[80 80 1050 850]); tiledlayout(3,2);
        for panel=1:6
            nexttile; hold on; grid on;
            for n=1:numel(results.Runs)
                r=results.Runs{n}; if ~strcmp(r.Case,cases{k}), continue; end
                switch panel
                    case 1
                        if strcmp(r.cfg.Scenario,'wheel_step')
                            y=r.wheel_speed(:,1)*60/(2*pi);
                        else
                            y=rotationCoordinates(qnormRows(r.q),r.cfg);
                        end
                    case 2
                        if strcmp(r.cfg.Scenario,'wheel_step')
                            y=r.wheel_reference(:,1)-r.wheel_speed(:,1);
                        else
                            qe=quatRows(conjugateRows(qnormRows(r.q_ref)),qnormRows(r.q));
                            y=2*atan2(vecnorm(qe(:,2:4),2,2),abs(qe(:,1)))*180/pi;
                        end
                    case 3, y=vecnorm(r.body_rate,2,2)*180/pi;
                    case 4, y=r.total_drawn_power;
                    case 5, y=r.total_drawn_energy;
                    case 6, y=max(abs(r.wheel_reference-r.wheel_speed),[],2);
                end
                plot(r.time,y,'DisplayName',r.Controller);
            end
            if panel==1
                if strcmp(cases{k},'WheelStep'), ylabel('Wheel 1 speed (rpm)');
                else, ylabel('Angle along command axis (deg)'); end
                legend('Location','best');
            elseif panel==2
                if strcmp(cases{k},'WheelStep'), ylabel('Wheel 1 error (rad/s)');
                else, ylabel('Pointing error (deg)'); end
            elseif panel==3, ylabel('Body-rate magnitude (deg/s)');
            elseif panel==4, ylabel('Total drawn power (W)');
            elseif panel==5, ylabel('Total drawn energy (J)');
            else, ylabel('Worst wheel error (rad/s)'); end
            xlabel('Time (s)');
        end
        savePlot(fig,results.Folder,[cases{k} '_comparison']);
        if ~cfg.ShowSummaryFigures, close(fig); end
    end
    if ~isempty(results.AttitudeMetrics)
        fig=figure('Name','Energy and maneuver completion','Visible',visible);
        a=results.AttitudeMetrics;
        good=isfinite(a.ManeuverCompletion_s);
        scatter(a.EnergyToComplete_J(good),a.ManeuverCompletion_s(good),40,'filled');
        grid on; xlabel('Drawn motor-terminal energy to completion (J)');
        ylabel('Maneuver completion time (s)');
        labels=a.Controller(good)+" / "+a.Case(good);
        text(a.EnergyToComplete_J(good),a.ManeuverCompletion_s(good),labels,'FontSize',8);
        savePlot(fig,results.Folder,'energy_vs_maneuver_completion');
        if ~cfg.ShowSummaryFigures, close(fig); end
    end
    if cfg.SaveMotorPlots && ~isempty(results.Folder)
        for n=1:numel(results.Runs)
            r=results.Runs{n}; fig=figure('Visible','off', ...
                'Name',[r.Engine ' | ' r.Case ' | ' r.Controller], ...
                'Position',[80 80 1200 900]); tiledlayout(4,3);
            for j=1:4
                nexttile; plot(r.time,r.wheel_speed(:,j)*60/(2*pi)); hold on;
                plot(r.time,r.wheel_reference(:,j)*60/(2*pi),'--');
                grid on; ylabel(sprintf('Wheel %d (rpm)',j));
                if j==1, title('Speed / reference'); legend('Actual','Reference'); end
                nexttile; plot(r.time,r.current(:,j)); grid on; ylabel('Current (A)');
                nexttile; plot(r.time,r.drawn_power(:,j)); grid on; ylabel('Drawn power (W)');
            end
            savePlot(fig,results.Folder,[r.Case '_' r.Controller '_motors']); close(fig);
        end
    end
end

function savePlot(fig,folder,name)
    if ~isempty(folder), exportgraphics(fig,fullfile(folder,[name '.png']),'Resolution',150); end
end

function row = sourceLabel(cfg,name)
    if isfield(cfg.gainSource,name), row=cfg.gainSource.(name);
    else, row='custom controller'; end
end

function t = appendRow(t,row)
    if isempty(t), t=row; else, t=[t;row]; end
end

function value = timeMean(t,y)
    value=trapz(t,y)/(t(end)-t(1));
end

function q = qnormRows(q)
    q=q./vecnorm(q,2,2);
end

function q = conjugateRows(q)
    q(:,2:4)=-q(:,2:4);
end

function q = quatRows(a,b)
    q=[a(:,1).*b(:,1)-sum(a(:,2:4).*b(:,2:4),2), ...
        a(:,1).*b(:,2:4)+b(:,1).*a(:,2:4)+cross(a(:,2:4),b(:,2:4),2)];
end

function v = rotateRows(q,v)
    v=v+2*cross(q(:,2:4),cross(q(:,2:4),v,2)+q(:,1).*v,2);
end

function [projection,crossAxis] = rotationCoordinates(q,cfg)
    initial=repmat(cfg.initial.q'/norm(cfg.initial.q),size(q,1),1);
    relative=quatRows(conjugateRows(initial),q);
    relative(relative(:,1)<0,:)=-relative(relative(:,1)<0,:);
    sine=vecnorm(relative(:,2:4),2,2);
    angle=2*atan2(sine,relative(:,1));
    vector=relative(:,2:4).*(angle./max(sine,1e-15))*180/pi;
    axis=cfg.TargetRotation_deg/norm(cfg.TargetRotation_deg);
    projection=vector*axis;
    crossAxis=vecnorm(vector-projection*axis',2,2);
end

%% Physics checks for the actual dynamics function, including motor input 2
function result = physicsChecks()
    P.J_locked=diag([0.03,0.04,0.05]);
    P.G=[-1 -1 1 1;-1 1 1 -1;1 1 1 1]/sqrt(3);
    P.Jwheel=1e-3*ones(4,1); P.Kt=.02*ones(4,1);
    P.damping=zeros(4,1); P.R=2*ones(4,1); P.L=.01*ones(4,1); P.Kb=P.Kt;
    P.J_effective=P.J_locked-P.G*diag(P.Jwheel)*P.G';
    q=[1;0;0;0]; w=zeros(3,1); speed=zeros(4,1); current=[.5;0;0;0];
    [~,wd,alpha]=attitude_dynamics(q,w,speed,current,zeros(3,1),P);
    axial=P.Kt.*current;
    assert(norm(wd+P.J_effective\(P.G*axial))<1e-12,'Body reaction sign failed.');
    sd=axial./P.Jwheel-alpha;
    assert(norm(P.J_locked*wd+P.G*(P.Jwheel.*sd))<1e-12,'Internal torque changed momentum.');
    q=[.8;.2;-.3;.45]; q=q/norm(q); w=[.2;-.1;.15];
    speed=[3;-4;2;-1]; current=[.01;-.02;.03;.01]; external=[.001;-.002;.0005];
    [qd,wd,alpha,H]=attitude_dynamics(q,w,speed,current,external,P);
    sd=(P.Kt.*current-P.damping.*speed)./P.Jwheel-alpha;
    assert(abs(q'*qd)<1e-12,'Quaternion derivative is not tangent to the unit sphere.');
    assert(norm(P.J_locked*wd+P.G*(P.Jwheel.*sd)+cross(w,H)-external)<1e-12, ...
        'Three-dimensional angular momentum balance failed.');
    kineticRate=H'*wd+(P.Jwheel.*(speed+P.G'*w))'*sd;
    expected=external'*w+(P.Kt.*current-P.damping.*speed)'*speed;
    assert(abs(kineticRate-expected)<1e-12,'Mechanical power balance failed.');
    for j=1:4
        A=[0 1 0;0 -P.damping(j)/P.Jwheel(j) P.Kt(j)/P.Jwheel(j); ...
            0 -P.Kb(j)/P.L(j) -P.R(j)/P.L(j)];
        B=[0 0;0 -1;1/P.L(j) 0];
        dx=A*[0;speed(j);current(j)]+B*[1;alpha(j)];
        assert(abs(dx(2)-sd(j))<1e-12,'Motor acceleration-feedback port failed.');
    end
    qz=[cos(pi/4),0,0,sin(pi/4)];
    assert(norm(rotateRows(qz,[1 0 0])-[0 1 0])<1e-12,'Quaternion rotation convention failed.');
    options=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.02);
    initial=[q;w;speed];
    [~,X]=ode45(@(~,x) freeRHS(x,P),[0 5],initial,options);
    [H,T]=invariants(X,P);
    assert(max(vecnorm(H-H(1,:),2,2))/norm(H(1,:))<1e-7,'Free-motion momentum drift.');
    assert(max(abs(T-T(1)))/T(1)<1e-7,'Free-motion energy drift.');
    P.damping=2e-4*ones(4,1);
    [~,X]=ode45(@(~,x) freeRHS(x,P),[0 5],initial,options);
    [H,T]=invariants(X,P);
    assert(max(vecnorm(H-H(1,:),2,2))/norm(H(1,:))<1e-7,'Friction changed total momentum.');
    assert(T(end)<T(1),'Friction should dissipate mechanical energy.');
    fprintf('PASS: motor/body coupling, quaternion, momentum, power balance and friction.\n');
    result=struct('Passed',true);
end

function dx = freeRHS(x,P)
    [qd,wd,alpha]=attitude_dynamics(x(1:4),x(5:7),x(8:11),zeros(4,1),zeros(3,1),P);
    sd=-P.damping.*x(8:11)./P.Jwheel-alpha;
    dx=[qd;wd;sd];
end

function [H,T] = invariants(X,P)
    w=X(:,5:7); speed=X(:,8:11); h=speed.*P.Jwheel';
    Hb=(P.J_locked*w')'+(P.G*h')';
    H=rotateRows(qnormRows(X(:,1:4)),Hb);
    T=.5*sum(w.*(P.J_locked*w')',2)+sum(w.*(P.G*h')',2)+.5*sum(speed.^2.*P.Jwheel',2);
end
