%% 1. Define Raw Data Arrays [6 V variant, 12 V variant]
motorNames = {'1509T006B - 6 V', '1509T012B - 12 V'};

R = [22, 92.7];                                          % Resistance, ohm
L = [570, 2282] * 1e-6;                                  % Inductance: microhenry -> H
Kt = [3.56, 7.13] * 1e-3;                                % Torque constant: mN*m/A -> N*m/A
Kb = [0.373, 0.747] * 1e-3 * 60/(2*pi);                  % Back-EMF constant: mV/rpm -> V/(rad/s)
J_rotor = [0.69, 0.69] * 1e-7;                           % Rotor inertia: g*cm^2 -> kg*m^2
J_flywheel = [2.60686, 2.60686] * 1e-8;                  % Added spinning inertia, kg*m^2
b = [3.27 * 10^-8, 3.27 * 10^-8];                        % Viscous damping, N*m*s/rad
max_voltage = [6,12];

%% 2. Create Motor Objects
% Initialize the 6V Motor
motor_6v = Motor(motorNames{1}, R(1), L(1), Kt(1), Kb(1), ...
    J_rotor(1), J_flywheel(1), b(1), max_voltage(1));

% Initialize the 12V Motor
motor_12v = Motor(motorNames{2}, R(2), L(2), Kt(2), Kb(2), ...
    J_rotor(2), J_flywheel(2), b(2), max_voltage(2));

%% 3. Examples of calling the properties
% You can now access any parameter or transfer function directly:
disp(motor_6v.max_voltage)       % Returns 22
