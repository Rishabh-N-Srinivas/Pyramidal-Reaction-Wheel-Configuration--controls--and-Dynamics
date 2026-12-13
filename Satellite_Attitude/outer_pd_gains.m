function [Outer, info, cfg] = outer_pd_gains(controllerName, voltage, gainProfile)
%OUTER_PD_GAINS Catalog of verified outer attitude PD tuning results.
%   Outer = outer_pd_gains('LQI',6,'Balanced') returns the saved Kp, Kd,
%   and torque limits in the format used by attitude_setup and Simulink.
%   With no arguments, the catalog returns the same 6 V LQI design.
%
%   [Outer,info,cfg] = outer_pd_gains('LQI',6,'Balanced') also returns the
%   source details and a configuration for replaying the tuned maneuver.
%   results = test_attitude_simple(cfg);

    arguments
        controllerName (1,1) string = "LQI"
        voltage (1,1) double = 6
        gainProfile (1,1) string = "Balanced"
    end

    catalog(1).ControllerName = 'LQI';
    catalog(1).MotorVoltage_V = 6;
    catalog(1).GainProfile = 'Balanced';
    catalog(1).SourceWorkbook = fullfile('Results','Satellite Attitude Results', ...
        'LQI 6V - Outer PD Tuning - 90 90 90.xlsx');
    catalog(1).OuterPDTrial = 40;
    catalog(1).InnerLQITrial = 117;
    catalog(1).Outer.Kp = 0.00048590135287066748*eye(3); % N*m/rad
    catalog(1).Outer.Kd = 0.0022225523547655755*eye(3);  % N*m*s/rad
    catalog(1).Outer.torqueMax = 2e-5*ones(3,1);        % N*m per axis
    catalog(1).Replay = struct( ...
        'TargetRotation_deg',[90;90;90], ...
        'StepTime_s',1,'StopTime_s',300, ...
        'PointingBand_deg',0.20,'BodyRateBand_deg_s',0.02,'PointingHold_s',2, ...
        'ReferenceSpeedLimit_rpm',6000,'WheelStopBand_rpm',1,'CompletionHold_s',1, ...
        'SpinDownTimeConstant_s',2,'SpinDownSampleTime_s',0.05);

    matches = strcmpi(controllerName,{catalog.ControllerName}) & ...
        [catalog.MotorVoltage_V]==voltage & strcmpi(gainProfile,{catalog.GainProfile});
    index = find(matches);
    if ~isscalar(index)
        error('outer_pd_gains:UnknownDesign', ...
            'No unique saved outer PD design for %s at %g V with the %s profile.', ...
            controllerName,voltage,gainProfile);
    end

    info = catalog(index);
    Outer = info.Outer;
    if nargout < 3, return; end

    replay = info.Replay;
    cfg = attitude_setup(info.ControllerName,'attitude_step',info.MotorVoltage_V,info.GainProfile);
    cfg.Outer = Outer;
    cfg.controllersToTest = {info.ControllerName};
    cfg.TargetRotation_deg = replay.TargetRotation_deg;
    cfg.AttitudeCases_deg = replay.TargetRotation_deg.';
    cfg.StepTime = replay.StepTime_s;
    cfg.AttitudeStopTime = replay.StopTime_s;
    cfg.metrics.SettlingFraction = 0;
    cfg.metrics.AttitudeAbsBand_deg = replay.PointingBand_deg;
    cfg.metrics.BodyRateBand_deg_s = replay.BodyRateBand_deg_s;
    cfg.metrics.AttitudeHold_s = replay.PointingHold_s;
    cfg.referenceSpeedLimit = replay.ReferenceSpeedLimit_rpm*2*pi/60;
    cfg.spinDown.WheelSpeedBand_rpm = replay.WheelStopBand_rpm;
    cfg.spinDown.HoldTime_s = replay.CompletionHold_s;
    cfg.spinDown.TimeConstant_s = replay.SpinDownTimeConstant_s;
    cfg.spinDown.SampleTime_s = replay.SpinDownSampleTime_s;
    cfg = attitude_setup(info.ControllerName,'attitude_step',cfg);
end
