%% Tune the LQR speed controller for the 6 V and 12 V motors
% Search speed and current state weights with a fixed voltage weight.
% Compute reference feedforward for every design.
% Each design is scored in the saved, voltage-limited Simulink model.
% Call saveLQRTuning() after tuning to save the two workbooks.

clear lqrResults saveLQRTuning;
tuningFolder = fileparts(mfilename('fullpath'));
motorTuningFolder = fileparts(tuningFolder);
projectFolder = fileparts(motorTuningFolder);
addpath(projectFolder,motorTuningFolder);
motor_setup;

[lqrResults,saveLQRTuning] = tune_motor_lq('LQR', ...
    {motor_6v,motor_12v},tuningFolder);
fprintf('\nCall saveLQRTuning() to save both workbooks.\n');
