%% VISUALIZE ATTITUDE SIMULATION IN AN EARTH ORBIT
%
% Run test_attitude_simple first so that "results" exists.
%
% This visualization:
%   1. Uses an example orbit from Aerospace Toolbox.
%   2. Uses the quaternion history from your Simulink result.
%
% IMPORTANT:
%   Your current attitude simulation does not calculate orbital motion
%   or orbit-dependent disturbances. The orbit below supplies visual
%   context; it was not part of the attitude dynamics simulation.

%% 1. Select an attitude simulation

% With one controller and one attitude case:
%   Runs{1} = wheel step
%   Runs{2} = attitude maneuver

runIndex = 2;

assert(exist('results','var') == 1, ...
    'Run test_attitude_simple first to create the results variable.');

assert(numel(results.Runs) >= runIndex, ...
    'results.Runs{%d} does not exist.',runIndex);

run = results.Runs{runIndex};

assert(strcmp(run.Scenario,'attitude_step'), ...
    'Selected run is not an attitude maneuver. Change runIndex.');

fprintf('Visualizing: %s | %s\n',run.Controller,run.Case);

%% 2. Read the simulation time and quaternions

t = run.time(:);       % seconds
q = run.q;             % scalar-first quaternion history, N-by-4

assert(size(q,2) == 4 && size(q,1) == numel(t), ...
    'Expected one scalar-first quaternion per time sample.');

assert(all(isfinite(t)) && all(isfinite(q(:))), ...
    'Time or quaternion data contain nonfinite values.');

% Normalize quaternions to remove small numerical drift.
qLength = vecnorm(q,2,2);

assert(all(qLength > 0), ...
    'Quaternion history contains a zero quaternion.');

q = q ./ qLength;

% Remove repeated time samples, if any.
[t,keep] = unique(t,'last');
q = q(keep,:);

% Start the scenario clock at zero.
t = t-t(1);

assert(numel(t) >= 2 && t(end) > 0, ...
    'Attitude history needs at least two distinct time samples.');

%% 3. Create an illustrative low-Earth orbit

scenarioStart = datetime(2026,1,1,12,0,0, ...
    'TimeZone','UTC');

scenarioStop = scenarioStart + seconds(t(end));

scenarioSampleTime = 1; % seconds

sc = satelliteScenario( ...
    scenarioStart, ...
    scenarioStop, ...
    scenarioSampleTime);

% EXAMPLE orbital elements, not a measured mission orbit.
earthRadius = 6378.137e3;     % approximate Earth radius, m
altitude = 500e3;             % example altitude, m

semiMajorAxis = earthRadius + altitude;
eccentricity = 0.001;
inclination = 51.6;           % degrees

RAAN = 0;                     % degrees
argumentOfPeriapsis = 0;      % degrees
trueAnomaly = 0;              % degrees

sat = satellite(sc, ...
    semiMajorAxis, ...
    eccentricity, ...
    inclination, ...
    RAAN, ...
    argumentOfPeriapsis, ...
    trueAnomaly, ...
    'Name','Reaction Wheel CubeSat');

%% 4. Apply the simulated attitude history

% Your model's q is scalar-first Hamilton and represents the
% body-to-inertial orientation.
%
% Aerospace Toolbox interprets these scalar-first values as a passive
% inertial-to-body coordinate transformation. Under the conventions used
% by your current model and Aerospace Toolbox, the same numerical
% quaternion represents those inverse descriptions.
%
% Before portfolio use, verify this visually with a known +90 degree
% single-axis test as described below.

attitudeTime = seconds(t);

attitudeTable = timetable( ...
    attitudeTime, q, ...
    'VariableNames',{'Attitude'});

pointAt(sat,attitudeTable, ...
    'CoordinateFrame','inertial', ...
    'Format','quaternion', ...
    'ExtrapolationMethod','fixed');

%% 5. Open the viewer

viewer = satelliteScenarioViewer(sc);

% Show the satellite body axes:
% x = red, y = green, z = blue.
coordinateAxes(sat);

% Focus the viewer on the satellite.
camtarget(viewer,sat);

% Play the scenario.
play(sc);