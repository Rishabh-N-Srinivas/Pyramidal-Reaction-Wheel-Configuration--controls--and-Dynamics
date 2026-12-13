function [cfg,P,Outer] = attitude_setup(controllerName,scenarioName,cfg,gainProfile)
%ATTITUDE_SETUP Configure the hand-built satellite_attitude.slx model.
%   [cfg,P,Outer] = attitude_setup;                 % PID, attitude step
%   [cfg,P,Outer] = attitude_setup('LQI','wheel_step');
%   [cfg,P,Outer] = attitude_setup('LQR','attitude_step',cfg);
%   [cfg,P,Outer] = attitude_setup('LQI','attitude_step',12,'Fast');
%
% Put this folder beside "Motor Tuning", with Motor.m/motor_setup.m above it.
% This function sets values; it never creates or rewires Simulink blocks.
% Pass an existing cfg to reuse it, or pass 6 or 12 to select a fresh motor.
% The optional fourth input selects Energy, Balanced, or Fast.
% Keep cfg, P and Outer in the base workspace for manual Simulink runs.

    if nargin < 1 || isempty(controllerName), controllerName = 'PID'; end
    if nargin < 2 || isempty(scenarioName), scenarioName = 'attitude_step'; end

    if nargin < 3, cfg = []; end
    if nargin < 4, gainProfile = []; end

    if isempty(cfg) || isnumeric(cfg)
        %% 1. Choose a motor and load its tuned wheel-speed gains
        thisFolder = fileparts(mfilename('fullpath'));
        projectFolder = fileparts(thisFolder);
        [wheelGains,gainInfo,motor] = reaction_wheel_gains(cfg,gainProfile);
        cfg = struct;

        cfg.folder = thisFolder;
        cfg.projectFolder = projectFolder;
        cfg.modelName = 'satellite_attitude';
        cfg.modelFile = fullfile(thisFolder,[cfg.modelName '.slx']);
        cfg.motorName = char(motor.name);
        cfg.Vmax = motor.max_voltage;
        cfg.Vmin = -cfg.Vmax;
        cfg.controllerNames = {'PID','LQR','LQI'};
        cfg.controllersToTest = cfg.controllerNames;

        %% 2. Complete locked-assembly inertia from your CAD screenshot
        % Must include the installed motors, wheels and mounting offsets.
        % Values were at assembly COM in g*mm^2; conversion to SI is 1e-9.
        P.J_locked = 1e-9*[3473000,-4227.092,11734.702; ...
            -4227.092,3310000,-2846.176;11734.702,-2846.176,3753000];

        % Elevation of the SHAFT above XY, not angle from Z or wheel disk.
        % Your stated 35.3 degrees above XY remains an assumption until CAD
        % confirms its reference. Use 90-35.3 if it was measured from Z.
        cfg.beta_deg = 35.3;
        a = cosd(cfg.beta_deg)/sqrt(2); c = sind(cfg.beta_deg);
        P.G = [-a,-a,a,a;-a,a,a,-a;c,c,c,c];
        % Columns: corners (+X,+Y), (+X,-Y), (-X,-Y), (-X,+Y).
        % All positive shaft directions point inward and upward.
        assert(rank(P.G)==3 && all(abs(vecnorm(P.G)-1)<1e-12));

        P.Jwheel = repmat(motor.inertia_total,4,1);
        P.R = repmat(motor.resistance,4,1);
        P.L = repmat(motor.inductance,4,1);
        P.Kt = repmat(motor.torque_const,4,1);
        P.Kb = repmat(motor.back_emf_const,4,1);
        P.damping = repmat(motor.damping,4,1);
        P.J_effective = P.J_locked-P.G*diag(P.Jwheel)*P.G';
        P.Gpinv = pinv(P.G);
        assert(norm(P.J_locked-P.J_locked','fro')<1e-12);
        assert(all(eig(P.J_effective)>0),'Check CAD inertia, units and wheel inertias.');
        cfg.P = P; % This structure contains only fixed-size numeric fields.

        %% 3. Motor State-Space block: retain your physical model
        % States/outputs remain [theta;Omega;current]. The second input is
        % alpha = shaftAxis'*bodyAcceleration, so Omega_dot includes -alpha.
        [A,B,C,D] = ssdata(motor.ss_model);
        assert(isequal(size(A),[3 3]) && isequal(size(B),[3 1]));
        assert(norm(C-eye(3),'fro')<1e-12 && norm(D)<1e-12);
        cfg.motorModel.A = A;
        cfg.motorModel.B_voltage = B;
        cfg.motorModel.B = [B,[0;-1;0]];
        cfg.motorModel.C = C;
        cfg.motorModel.D = zeros(3,2);

        %% 4. Tuned wheel-speed controllers for the selected motor
        cfg.gains = wheelGains;
        cfg.design = gainInfo.Design;
        cfg.gainProfile = gainInfo.Profile;
        cfg.gainSource = gainInfo.Source;
        cfg.nominalSpeed = gainInfo.TargetSpeed;

        % Optional MAT-file overrides for replaying custom or older designs.
        cfg.loadSaved.PID = false;
        cfg.loadSaved.LQR = false;
        cfg.loadSaved.LQI = false;
        cfg.gainFiles.PID = fullfile(projectFolder,'Motor Tuning', ...
            'PID tuning','tuned_motor_gains.mat');
        cfg.gainFiles.LQR = fullfile(projectFolder,'Motor Tuning', ...
            'LQR tuning','tuned_lqr_gains.mat');
        cfg.gainFiles.LQI = fullfile(projectFolder,'Motor Tuning', ...
            'LQI tuning','tuned_lqi_gains.mat');

        %% 5. ONE shared outer attitude PD controller for every wheel design
        % q is scalar-first Hamilton, body-to-inertial; omega is in body axes.
        Outer.Kp = diag([5e-5,5e-5,5e-5]);    % N*m per radian (small angles)
        Outer.Kd = diag([5e-4,5e-4,5e-4]);    % N*m per rad/s
        Outer.torqueMax = 2e-5*ones(3,1);    % chosen simulation limit, N*m
        cfg.Outer = Outer;
        cfg.referenceSpeedLimit = 6000*2*pi/60; % chosen reference limit, rad/s
        % This is not a manufacturer-certified maximum wheel speed.

        %% 6. Initial conditions, disturbances and fixed-step commands
        cfg.initial.q = [1;0;0;0];
        cfg.initial.bodyRate = zeros(3,1);
        cfg.initial.motor = zeros(3,4); % columns are [theta;Omega;current]
        cfg.tauExternal = zeros(3,1); % no orbit/environment torques in this stage
        cfg.StepTime = 1;
        cfg.WheelStopTime = 4;
        cfg.AttitudeStopTime = 150;
        cfg.WheelStepReference = cfg.nominalSpeed*ones(4,1);
        cfg.TargetRotation_deg = [10;0;0]; % rotation vector from INITIAL attitude
        cfg.AttitudeCases_deg = [10 0 0;0 10 0;0 0 10]; % one maneuver per row

        %% 7. Integration, metrics and exports
        cfg.RelTol = 1e-7;
        cfg.AbsTol = 1e-9;
        cfg.WheelMaxStep = 1e-4;
        cfg.AttitudeMaxStep = 0.005;
        cfg.metrics.SettlingFraction = 0.02;
        cfg.metrics.WheelAbsBand_rad_s = 0.05;
        cfg.metrics.AttitudeAbsBand_deg = 0.05;
        cfg.metrics.BodyRateBand_deg_s = 0.02;
        cfg.metrics.WheelTail_s = 0.5;
        cfg.metrics.AttitudeTail_s = 2;
        cfg.metrics.WheelHold_s = 0.25;
        cfg.metrics.AttitudeHold_s = 1;
        cfg.metrics.MaxMomentumRelative = 1e-5;
        cfg.metrics.MaxQuaternionNormError = 1e-6;
        cfg.goals.AttitudeSettling_s = 90;
        cfg.goals.AttitudeOvershoot_pct = 15;
        cfg.goals.AttitudeTailError_deg = 0.2;
        cfg.SaveResults = true;
        cfg.MakePlots = true;
        cfg.ShowSummaryFigures = true;
        cfg.SaveMotorPlots = true;
        cfg.ExportExcel = true;
    elseif ~isempty(gainProfile)
        [cfg.gains,gainInfo] = reaction_wheel_gains(cfg.Vmax,gainProfile);
        assert(strcmp(cfg.motorName,gainInfo.MotorName), ...
            'Build a fresh configuration to switch motor voltage.');
        cfg.design = gainInfo.Design;
        cfg.gainProfile = gainInfo.Profile;
        cfg.gainSource = gainInfo.Source;
    end

    cfg = loadSavedDesigns(cfg);

    %% Select a controller/scenario without rebuilding the physical model
    cfg.ControllerName = upper(char(controllerName));
    cfg.ControllerID = find(strcmpi(cfg.controllerNames,cfg.ControllerName),1);
    assert(~isempty(cfg.ControllerID),'Unknown controller: %s.',cfg.ControllerName);
    cfg.Scenario = lower(char(scenarioName));
    switch cfg.Scenario
        case 'wheel_step'
            cfg.UseAttitude = 0;
            cfg.StopTime = cfg.WheelStopTime;
            cfg.MaxStep = cfg.WheelMaxStep;
        case 'attitude_step'
            cfg.UseAttitude = 1;
            cfg.StopTime = cfg.AttitudeStopTime;
            cfg.MaxStep = cfg.AttitudeMaxStep;
        otherwise
            error('Use wheel_step or attitude_step.');
    end
    assert(cfg.StepTime>0 && cfg.StepTime<cfg.StopTime);
    assert(norm(cfg.TargetRotation_deg)>0 && norm(cfg.TargetRotation_deg)<170, ...
        'Use a nonzero fixed attitude step smaller than 170 degrees.');
    q0 = cfg.initial.q/norm(cfg.initial.q);
    angle = norm(cfg.TargetRotation_deg)*pi/180;
    axis = cfg.TargetRotation_deg/norm(cfg.TargetRotation_deg);
    dq = [cos(angle/2);sin(angle/2)*axis];
    cfg.qTarget = quatProduct(q0,dq);
    if ~cfg.UseAttitude, cfg.qTarget = q0; end

    time = [0; cfg.StepTime; cfg.StepTime; cfg.StopTime];

    qValues = [q0.'; q0.'; cfg.qTarget.'; cfg.qTarget.'];
    wheelValues = [zeros(2,4); repmat(cfg.WheelStepReference.', 2, 1)];

    cfg.qReference = [time, qValues];
    cfg.wheelReference = [time, wheelValues];

    P = cfg.P;
    Outer = cfg.Outer;
    cfg = setupSpinDown(cfg,P);
end

function cfg = setupSpinDown(cfg,P)
    if ~isfield(cfg,'spinDown'), cfg.spinDown = struct; end
    defaults = struct('WheelSpeedBand_rpm',1,'HoldTime_s',1, ...
        'TimeConstant_s',2,'SampleTime_s',0.05);
    for name = fieldnames(defaults)'
        key = name{1};
        if ~isfield(cfg.spinDown,key), cfg.spinDown.(key) = defaults.(key); end
        validateattributes(cfg.spinDown.(key),{'numeric'}, ...
            {'real','finite','scalar','positive'},mfilename,['cfg.spinDown.' key]);
    end

    angleBand = max(cfg.metrics.AttitudeAbsBand_deg, ...
        cfg.metrics.SettlingFraction*norm(cfg.TargetRotation_deg));
    cfg.spinDown.PointingAngleBand_deg = angleBand;
    cfg.spinDown.PointingSettings = [cfg.StepTime;cfg.UseAttitude; ...
        cosd(min(angleBand,180)/2);cfg.metrics.BodyRateBand_deg_s*pi/180; ...
        cfg.metrics.AttitudeHold_s];

    % J maps wheel speed to shaft momentum. The null-space component of
    % shaft momentum makes no contribution to spacecraft angular momentum.
    J = diag(P.Jwheel);
    nullProjector = eye(4)-P.Gpinv*P.G;
    cfg.spinDown.ReferenceDecay = -(J\(nullProjector*J))/cfg.spinDown.TimeConstant_s;
end

function cfg = loadSavedDesigns(cfg)
    for name = {'PID','LQR','LQI'}
        key = name{1};
        if ~cfg.loadSaved.(key), continue; end
        file = cfg.gainFiles.(key);
        assert(isfile(file),'Missing %s gains file: %s',key,file);
        g = load(file);
        assert(isfield(g,'Vmax') && abs(g.Vmax-cfg.Vmax)<1e-9, ...
            '%s gains do not match the configured %g V motor.',key,cfg.Vmax);
        if isfield(g,'motorName')
            assert(strcmp(char(g.motorName),cfg.motorName), ...
                '%s gains identify a different motor: %s.',key,char(g.motorName));
        end
        switch key
            case 'PID'
                fields = {'Kp','Ki','Kd','N','b','Kaw','Ff'};
                for k=1:numel(fields), cfg.gains.PID.(fields{k}) = g.(fields{k}); end
            case 'LQR'
                cfg.gains.LQR.K_omega = g.K_omega;
                cfg.gains.LQR.K_current = g.K_current;
                cfg.gains.LQR.Nbar = g.Nbar_LQR;
            case 'LQI'
                cfg.gains.LQI.K_omega = g.K_omega_LQI;
                cfg.gains.LQI.K_current = g.K_current_LQI;
                cfg.gains.LQI.K_integral = g.K_integral_LQI;
                cfg.gains.LQI.Kaw = g.Kaw_LQI;
        end
        cfg.gainSource.(key) = sprintf('saved %g V design: %s',cfg.Vmax,file);
    end
end

function q = quatProduct(a,b)
    q = [a(1)*b(1)-dot(a(2:4),b(2:4)); ...
        a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
