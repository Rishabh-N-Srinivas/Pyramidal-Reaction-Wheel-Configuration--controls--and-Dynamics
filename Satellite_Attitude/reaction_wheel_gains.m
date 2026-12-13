function [gains,info,motor] = reaction_wheel_gains(voltage,profile)
%REACTION_WHEEL_GAINS Tuned PID, LQR, and LQI wheel-speed gains by motor.
%   gains = reaction_wheel_gains(6) returns the 6 V Balanced gains.
%   [gains,info,motor] = reaction_wheel_gains(12,'Fast') also returns the
%   source information and the matching physical Motor object.
%
%   The tables use the Comparison sheets in the original tuning workbooks
%   in Motor Tuning. Rows are Energy, Balanced, and Fast. The gains were
%   tuned at 3000 rpm. LQI's K_integral multiplies reference minus speed.

    if nargin < 1 || isempty(voltage), voltage = 6; end
    if nargin < 2 || isempty(profile), profile = 'Balanced'; end
    assert(isnumeric(voltage) && isscalar(voltage) && any(voltage == [6 12]), ...
        'Choose the 6 V or 12 V motor.');
    profiles = {'Energy','Balanced','Fast'};
    profile = validatestring(profile,profiles,mfilename,'profile');
    row = find(strcmp(profiles,profile),1);

    switch voltage
        case 6
            motorName = '1509T006B - 6 V';
            feedforward = 0.0037639662780820111;
            % PID columns: Kp, Ki, Kd, N, b, Kaw
            pid = [
                0.029577590464573894, 0.53274195707525152, 4.2497189200981456e-10, 1207.5116152935259, 0.11538234625178417, 32.445657400309742;  % Energy
                0.029577590464573894, 0.53274195707525152, 4.2497189200981456e-10, 1207.5116152935259, 0.11538234625178417, 32.445657400309742;  % Balanced
                0.072076632461786555, 2.8301501720648297, 3.3019807768900532e-10, 1479.0060667196913, 0.14064284105857633, 16.257289549530100  % Fast
            ];
            % LQR columns: K_omega, K_current, Nbar, q_omega, q_current
            lqr = [
                0.024050294021720424, 25.812909046767921, 0.028051362020541010, 0.21180157667859273, 0.37211726948969392;  % Energy
                0.024050294021720424, 25.812909046767921, 0.028051362020541010, 0.21180157667859273, 0.37211726948969392;  % Balanced
                0.28628639649189291, 11.460084863083152, 0.29015562815621732, 23.077347118984402, 0.12879255150271501  % Fast
            ];
            % LQI columns: K_omega, K_current, K_integral, Kaw, q_omega, q_current, q_integral
            lqi = [
                0.043284989498611454, 8.7010542785804379, 0.78266146494318345, 10.332538698714892, 0.25320176895194790, 0.094360936646981586, 0.41984129815813576;  % Energy
                0.044909113093878114, 7.6946424262071718, 0.82654370830590251, 10.602064725404436, 0.28810203304738141, 0.081788152041481502, 0.46824042146432732;  % Balanced
                0.13857723065404678, 0.17079716386124261, 8.3237109009534347, 39.653954495347890, 2.8487172863199399, 0.00033646681403655003, 47.486616783046301  % Fast
            ];
            trials = [117 60 119; 117 60 117; 166 136 160];
        case 12
            motorName = '1509T012B - 12 V';
            feedforward = 0.0075584704119313452;
            % PID columns: Kp, Ki, Kd, N, b, Kaw
            pid = [
                0.10154169116612498, 2.0077014787864909, 5.7935404437496475e-10, 87.173562305595595, 0.037397554895956586, 3.9663519098307867;  % Energy
                0.10154169116612498, 2.0077014787864909, 5.7935404437496475e-10, 87.173562305595595, 0.037397554895956586, 3.9663519098307867;  % Balanced
                0.20113635180521294, 9.6762528506175549, 3.2126416341639480e-10, 50.228465257035772, 0.13313049713335273, 52.170402803429788  % Fast
            ];
            % LQR columns: K_omega, K_current, Nbar, q_omega, q_current
            lqr = [
                0.051313848313794146, 109.89848303810766, 0.059376341221566459, 0.23767495970642430, 0.37744904403627333;  % Energy
                0.051313848313794146, 109.89848303810766, 0.059376341221566459, 0.23767495970642430, 0.37744904403627333;  % Balanced
                0.58128470304463764, 47.211955298641946, 0.58905969953486714, 23.778479584851993, 0.12548273743822755  % Fast
            ];
            % LQI columns: K_omega, K_current, K_integral, Kaw, q_omega, q_current, q_integral
            lqi = [
                0.089028143800681359, 28.675410599285641, 1.5988690369382010, 11.904740814789410, 0.28251569864420167, 0.071081350498527193, 0.43802918376966765;  % Energy
                0.089028143800681359, 28.675410599285641, 1.5988690369382010, 11.904740814789410, 0.28251569864420167, 0.071081350498527193, 0.43802918376966765;  % Balanced
                0.37397476096129978, 0.78784226538662894, 26.640974050432124, 88.400926070327870, 5.4210949601547735, 0.00021735207386445649, 121.61228846888670  % Fast
            ];
            trials = [120 58 121; 120 58 121; 154 130 161];
    end

    gains.PID = cell2struct(num2cell(pid(row,:)),{'Kp','Ki','Kd','N','b','Kaw'},2);
    gains.PID.Ff = feedforward;
    gains.LQR = cell2struct(num2cell(lqr(row,1:3)),{'K_omega','K_current','Nbar'},2);
    gains.LQI = cell2struct(num2cell(lqi(row,1:4)),{'K_omega','K_current','K_integral','Kaw'},2);

    info.MotorName = motorName;
    info.Voltage = voltage;
    info.Profile = profile;
    info.TargetSpeed = 3000*2*pi/60;
    info.Design.LQR = struct('q_omega',lqr(row,4),'q_current',lqr(row,5),'r_voltage',0.1);
    info.Design.LQI = struct('q_omega',lqi(row,5),'q_current',lqi(row,6), ...
        'q_integral',lqi(row,7),'r_voltage',0.1,'Kaw',gains.LQI.Kaw);
    controllers = {'PID','LQR','LQI'};
    for k = 1:numel(controllers)
        name = controllers{k};
        info.Source.(name) = sprintf('%s tuning results - %gv.xlsx, %s, trial %d', ...
            name,voltage,profile,trials(row,k));
    end

    if nargout > 2
        motor = selectMotor(voltage);
        assert(strcmp(motor.name,motorName) && motor.max_voltage == voltage, ...
            'The physical motor does not match the gain catalog.');
    end
end

function motor = selectMotor(voltage)
    addpath(fileparts(fileparts(mfilename('fullpath'))));
    motor_setup;
    if voltage == 6
        motor = motor_6v;
    else
        motor = motor_12v;
    end
end
