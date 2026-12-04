% Motor_Characterization.m
clear;
clc;
close all;

% Initialize the motor objects and base parameters
motor_setup; 

%% Step-response characteristics
info1 = stepinfo(motor_6v.omega_tf) 
info2 = stepinfo(motor_12v.omega_tf) 

%%
figure; 
step(motor_6v.omega_tf, motor_12v.omega_tf); 
grid on; 
ylabel('omega rad/s')
legend(motorNames, 'Location','best'); 

%% Poles and zeros
figure; 
pzmap(motor_6v.omega_tf, motor_12v.omega_tf); 
grid on; 
legend(motorNames, 'Location','best'); 

%% Bode plot (Speed)
figure; 
bode(motor_6v.omega_tf, motor_12v.omega_tf); 
grid on; 
legend(motorNames, 'Location','best'); 

%% Nichols plot
figure; 
nichols(motor_6v.omega_tf, motor_12v.omega_tf); 
grid on; 
legend(motorNames, 'Location','best'); 

%% 4. Energy analysis: run speed experiment
% The experiment starts from rest with zero current and speed.

%% Targets and settings
targetSpeed_rpm = 3000;
targetSpeed = targetSpeed_rpm * 2*pi/60;      % rad/s

voltageLimit = [6, 12];
settlingTolerance = 0.02;

assert(targetSpeed > 0, 'Target must be positive for this experiment.');

%% Group the motor models using the new OOP structure
Gspeed = {motor_6v.omega_tf, motor_12v.omega_tf};
Gcurrent = {motor_6v.current_tf, motor_12v.current_tf};
Gcharge = {motor_6v.charge_tf, motor_12v.charge_tf};

colors = lines(2);
energyRuns = struct([]);

%% Initialize results for this experiment
appliedVoltage = zeros(2,1);
timeToGoal = zeros(2,1);
energyToGoal = zeros(2,1);
speedAtGoal_rpm = zeros(2,1);

%% Four separate figures for this experiment
fig1 = figure('Name','Speed target - Response','Color','w'); 
ax1 = axes('Parent',fig1); 
hold(ax1,'on');
grid(ax1,'on');

fig2 = figure('Name','Speed target - Current','Color','w'); 
ax2 = axes('Parent',fig2); 
hold(ax2,'on');
grid(ax2,'on');

fig3 = figure('Name','Speed target - Power','Color','w'); 
ax3 = axes('Parent',fig3); 
hold(ax3,'on');
grid(ax3,'on');

fig4 = figure('Name','Speed target - Energy','Color','w'); 
ax4 = axes('Parent',fig4); 
hold(ax4,'on');
grid(ax4,'on');

%% Simulate both motors
for k = 1:2

    % Select voltage for this experiment.
    V = targetSpeed / dcgain(Gspeed{k});

    assert(V > 0 && V <= voltageLimit(k), ...
        'Requested voltage exceeds the limit or is nonpositive.');

    appliedVoltage(k) = V;

    %% Determine simulation duration
    motorPoles = pole(Gspeed{k});

    assert(all(real(motorPoles) < 0), ...
        'A stable speed plant is required.');

    tauSlow = 1/min(-real(motorPoles));
    
    tEnd = 10*tauSlow;
    t = linspace(0,tEnd,20001).';

    %% Constant-voltage responses
    speed = step(V*Gspeed{k},t);       % rad/s
    current = step(V*Gcurrent{k},t);   % A
    charge = step(V*Gcharge{k},t);     % C

    power = V * current;              % W
    energy = V * charge;              % J

    %% Find the target time
    % Speed: settling within the specified tolerance
    info = stepinfo(speed,t,targetSpeed, ...
        'SettlingTimeThreshold',settlingTolerance);

    tGoal = info.SettlingTime;
    response = speed * 60/(2*pi);

    assert(isfinite(tGoal) && tGoal <= tEnd, ...
        'The target criterion was not met.');

    %% Results at the target time
    timeToGoal(k) = tGoal;
    energyToGoal(k) = interp1(t,energy,tGoal);

    speedAtGoal_rpm(k) = ...
        interp1(t,speed,tGoal)*60/(2*pi);

    %% Store complete simulation data
    energyRuns(k).experiment = 'Speed target';
    energyRuns(k).time = t;
    energyRuns(k).voltage = V;
    energyRuns(k).speed_rad_s = speed;
    energyRuns(k).current_A = current;
    energyRuns(k).power_W = power;
    energyRuns(k).energy_J = energy;
    energyRuns(k).timeToGoal_s = tGoal;

    %% Plot up to this experiment's target time
    % Plot truncation does not simulate braking or switching off.
    tPlot = [t(t < tGoal); tGoal];

    plot(ax1,tPlot,interp1(t,response,tPlot), ...
        'Color',colors(k,:),'LineWidth',1.5, ...
        'DisplayName',motorNames{k});

    plot(ax2,tPlot,interp1(t,current,tPlot)*1000, ...
        'Color',colors(k,:),'LineWidth',1.5, ...
        'DisplayName',motorNames{k});

    plot(ax3,tPlot,interp1(t,power,tPlot), ...
        'Color',colors(k,:),'LineWidth',1.5, ...
        'DisplayName',motorNames{k});

    plot(ax4,tPlot,interp1(t,energy,tPlot), ...
        'Color',colors(k,:),'LineWidth',1.5, ...
        'DisplayName',motorNames{k});
end

%% Label the figures
xlabel(ax1,'Time (s)');
ylabel(ax1,'Wheel speed (rpm)');
title(ax1,sprintf('Speed response until %.1f%% settling', ...
    100*settlingTolerance));
yline(ax1,targetSpeed_rpm,'k--','Target', ...
    'HandleVisibility','off');

xlabel(ax2,'Time (s)');
ylabel(ax2,'Motor current (mA)');
title(ax2,'Speed target: current');

xlabel(ax3,'Time (s)');
ylabel(ax3,'Motor input power (W)');
title(ax3,'Speed target: electrical power');

xlabel(ax4,'Time (s)');
ylabel(ax4,'Motor input energy (J)');
title(ax4,'Speed target: cumulative electrical energy');

legend(ax1,'show','Location','best');
legend(ax2,'show','Location','best');
legend(ax3,'show','Location','best');
legend(ax4,'show','Location','best');

%% Create and retain separate results tables
EnergyResults = table( ...
    motorNames.',appliedVoltage,timeToGoal,energyToGoal, ...
    speedAtGoal_rpm, ...
    'VariableNames',{ ...
    'Motor','AppliedVoltage_V','TimeToGoal_s', ...
    'EnergyToGoal_J','SpeedAtGoal_rpm'});

fprintf('\nENERGY ANALYSIS: Speed target\n'); 
disp(EnergyResults);