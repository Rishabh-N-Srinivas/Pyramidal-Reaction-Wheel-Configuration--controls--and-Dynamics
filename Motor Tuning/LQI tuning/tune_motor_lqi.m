%% Tune the LQI speed controller for the 6 V and 12 V motors
% Search speed, current, and integrated-error state weights.
% Tune the anti-windup rate independently of the state weights.
% Each design is scored in the saved, voltage-limited Simulink model.
% Call saveLQITuning() after tuning to save the two workbooks.

clear lqiResults saveLQITuning;
tuningFolder = fileparts(mfilename('fullpath'));
motorTuningFolder = fileparts(tuningFolder);
projectFolder = fileparts(motorTuningFolder);
addpath(projectFolder,motorTuningFolder);
motor_setup;

[lqiResults,saveLQITuning] = tune_motor_lq('LQI', ...
    {motor_6v,motor_12v},tuningFolder);
fprintf('\nCall saveLQITuning() to save both workbooks.\n');
