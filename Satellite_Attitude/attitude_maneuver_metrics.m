function [pointing_s,complete_s,finalWheel_rpm] = attitude_maneuver_metrics( ...
    t,error_deg,bodyRate_deg_s,wheel_rad_s,spinDownTime,cfg)
%ATTITUDE_MANEUVER_METRICS Confirm pointing and wheel speed at maneuver end.
    wheel_rpm = max(abs(wheel_rad_s),[],2)*60/(2*pi);
    finalWheel_rpm = wheel_rpm(end);
    pointing_s = NaN;
    complete_s = NaN;
    if ~cfg.UseAttitude || ~isfinite(spinDownTime), return; end
    pointing_s = spinDownTime-cfg.StepTime;

    ready = t>=spinDownTime & error_deg<=cfg.spinDown.PointingAngleBand_deg ...
        & bodyRate_deg_s<=cfg.metrics.BodyRateBand_deg_s ...
        & wheel_rpm<=cfg.spinDown.WheelSpeedBand_rpm;
    start = find(~ready,1,'last');
    if isempty(start), start = 0; end
    if start==numel(t), return; end

    confirmed = t(start+1)+cfg.spinDown.HoldTime_s;
    if confirmed<=t(end), complete_s=confirmed-cfg.StepTime; end
end
