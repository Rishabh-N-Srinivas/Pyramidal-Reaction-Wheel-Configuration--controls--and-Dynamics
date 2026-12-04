function [cfg,P,Outer] = attitude_setup(controllerName,scenarioName,cfg)
%ATTITUDE_SETUP Configure the hand-built satellite_attitude.slx model.
%   [cfg,P,Outer] = attitude_setup;                 % PID, attitude step
%   [cfg,P,Outer] = attitude_setup('LQI','wheel_step');
%   [cfg,P,Outer] = attitude_setup('LQR','attitude_step',cfg);
%
% Put this folder beside "Motor Tuning", with Motor.m/motor_setup.m above it.
% This function sets values; it never creates or rewires Simulink blocks.
% The optional third input reuses an existing configuration and motor design.
% Keep cfg, P and Outer in the base workspace for manual Simulink runs.

    if nargin < 1 || isempty(controllerName), controllerName = 'PID'; end
    if nargin < 2 || isempty(scenarioName), scenarioName = 'attitude_step'; end

    if nargin < 3 || isempty(cfg)
        %% 1. Paths and your existing 6 V physical motor object
        thisFolder = fileparts(mfilename('fullpath'));
        projectFolder = fileparts(thisFolder);
        addpath(thisFolder,projectFolder);
        motor = loadSelectedMotor();
        assert(abs(motor.max_voltage-6) < 1e-12, ...
            'This first comparison is configured for the 6 V motor.');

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
        % Your stated 54.7 degrees above XY remains an assumption until CAD
        % confirms its reference. Use 90-54.7 if it was measured from Z.
        cfg.beta_deg = 90 - 54.7;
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

        %% 4. Editable 6 V baseline wheel controllers, NOT optimized profiles
        % These use the starting designs in your uploaded setup/metrics files.
        % No 12 V saved gains are loaded automatically.
        cfg.gains.PID.Kp = 0.0587165113301753;
        cfg.gains.PID.Ki = 0.690049616376196;
        cfg.gains.PID.Kd = 1.47554594650596e-7;
        cfg.gains.PID.N = 50;
        cfg.gains.PID.b = 1;
        cfg.gains.PID.Kaw = cfg.gains.PID.Ki/cfg.gains.PID.Kp;
        cfg.gains.PID.Ff = 1/dcgain(motor.omega_tf);

        cfg.design.LQR.q_omega = 1;
        cfg.design.LQR.q_current = 0.1;
        cfg.design.LQR.r_voltage = 0.1;
        cfg.design.LQI.q_omega = 1;
        cfg.design.LQI.q_current = 0.1;
        cfg.design.LQI.q_integral = 1;
        cfg.design.LQI.r_voltage = 0.1;
        cfg.design.LQI.Kaw = 50;
        cfg.nominalSpeed = 3000*2*pi/60;
        omegaScale = cfg.nominalSpeed;
        currentScale = cfg.Vmax/motor.resistance;
        integralScale = omegaScale*0.05;
        As = A(2:3,2:3); Bs = B(2:3,:); Cs = [1 0];
        d = cfg.design.LQR;
        Q = diag([d.q_omega/omegaScale^2,d.q_current/currentScale^2]);
        R = d.r_voltage/cfg.Vmax^2;
        K = lqr(As,Bs,Q,R);
        cfg.gains.LQR.K_omega = K(1);
        cfg.gains.LQR.K_current = K(2);
        cfg.gains.LQR.Nbar = -1/(Cs*((As-Bs*K)\Bs));
        d = cfg.design.LQI;
        Q = diag([d.q_omega/omegaScale^2,d.q_current/currentScale^2, ...
            d.q_integral/integralScale^2]);
        R = d.r_voltage/cfg.Vmax^2;
        K = lqi(ss(As,Bs,Cs,0),Q,R);
        cfg.gains.LQI.K_omega = K(1);
        cfg.gains.LQI.K_current = K(2);
        cfg.gains.LQI.K_integral = -K(3);
        cfg.gains.LQI.Kaw = d.Kaw;
        cfg.gainSource.PID = '6 V editable baseline';
        cfg.gainSource.LQR = '6 V editable baseline';
        cfg.gainSource.LQI = '6 V editable baseline';

        % Change an individual flag to true ONLY after saving a 6 V design.
        cfg.loadSaved.PID = false;
        cfg.loadSaved.LQR = false;
        cfg.loadSaved.LQI = false;
        cfg.gainFiles.PID = fullfile(projectFolder,'Motor Tuning', ...
            'PID tuning','tuned_motor_gains.mat');
        cfg.gainFiles.LQR = fullfile(projectFolder,'Motor Tuning', ...
            'LQR tuning','tuned_lqr_gains.mat');
        cfg.gainFiles.LQI = fullfile(projectFolder,'Motor Tuning', ...
            'LQI tuning','tuned_lqi_gains.mat');
        cfg = loadSavedDesigns(cfg);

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
        cfg.AttitudeStopTime = 120;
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
    end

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
    time = [0;cfg.StepTime;cfg.StopTime];
    cfg.qReference = timeseries([q0';cfg.qTarget';cfg.qTarget'],time);
    cfg.qReference = setinterpmethod(cfg.qReference,'zoh');
    cfg.wheelReference = timeseries([zeros(1,4); ...
        cfg.WheelStepReference';cfg.WheelStepReference'],time);
    cfg.wheelReference = setinterpmethod(cfg.wheelReference,'zoh');
    P = cfg.P;
    Outer = cfg.Outer;
end

function motor = loadSelectedMotor()
    % Isolate any clear statements in an older motor_setup from the caller.
    motor_setup;
    motor = motor_6v; % The selected first-version motor: 6 V.
end

function cfg = loadSavedDesigns(cfg)
    for name = {'PID','LQR','LQI'}
        key = name{1};
        if ~cfg.loadSaved.(key), continue; end
        file = cfg.gainFiles.(key);
        assert(isfile(file),'Missing %s gains file: %s',key,file);
        g = load(file);
        assert(isfield(g,'Vmax') && abs(g.Vmax-cfg.Vmax)<1e-9, ...
            '%s gains are not identified as a matching 6 V design. Retune/select the correct file.',key);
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
        cfg.gainSource.(key) = ['saved 6 V design: ' file];
    end
end

function q = quatProduct(a,b)
    q = [a(1)*b(1)-dot(a(2:4),b(2:4)); ...
        a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
