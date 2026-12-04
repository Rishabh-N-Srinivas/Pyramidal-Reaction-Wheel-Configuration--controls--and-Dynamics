classdef Motor
    properties
        % Base Parameters
        name
        resistance
        inductance
        torque_const
        back_emf_const
        inertia_rotor
        inertia_flywheel
        inertia_total
        damping
        max_voltage

        % Transfer Functions
        omega_tf     % W(s)/V(s)
        theta_tf     % Theta(s)/V(s)
        current_tf   % I(s)/V(s)
        charge_tf    % Q(s)/V(s)

        % State Space Model
        ss_model     % Full state-space representation

        % Two-state motor model for attitude_setup section 5.
        % State order: [current; wheel speed]. Input: voltage.
        % Output: wheel speed. The original ss_model above keeps its
        % original [theta; wheel speed; current] state/output order.
        Am
        Bm
        Cm
        Dm
        motor_ss

        % Motor speed LQR, constructed once with each Motor object.
        % Same normalization and default weights as attitude_setup section 5.
        currentScale
        speedScale
        Qmotor
        Rmotor
        Kmotor       % [current feedback gain, speed feedback gain]
        Nmotor       % Reference feedforward gain
        motor_lqr_ss % Nominal speed reference -> speed; no saturation
    end

    methods
        function obj = Motor(name, R, L, Kt, Kb, J_rot, J_fly, b, max_V)
            % Assign base properties
            obj.name = name;
            obj.resistance = R;
            obj.inductance = L;
            obj.torque_const = Kt;
            obj.back_emf_const = Kb;
            obj.inertia_rotor = J_rot;
            obj.inertia_flywheel = J_fly;
            obj.damping = b;
            obj.max_voltage = max_V;

            % Calculate total inertia
            obj.inertia_total = J_rot + J_fly;
            J = obj.inertia_total;

            % Calculate denominator for transfer functions
            den = [L*J, L*b + R*J, R*b + Kt*Kb];

            % Generate transfer functions
            obj.omega_tf = tf(Kt, den);
            obj.theta_tf = tf(Kt, [den, 0]);
            obj.current_tf = tf([J, b], den);
            obj.charge_tf = tf([J, b], [den, 0]);

            % Generate State Space Model
            % States: x = [theta (position); omega (velocity); i (current)]
            % Input:  u = V (voltage)
            % Output: y = [theta; omega; i]

            A_motor = [0,     1,      0; 
                0,    -b/J,    Kt/J; 
                0,    -Kb/L,  -R/L];

            B_motor = [0; 
                0; 
                1/L];

            C_motor = eye(3);       % Identity matrix to output all 3 states
            D_motor = zeros(3, 1);  % No direct feedthrough

            % Create model and assign labels
            obj.ss_model = ss(A_motor, B_motor, C_motor, D_motor);
            obj.ss_model.StateName = {'Position', 'Velocity', 'Current'};
            obj.ss_model.InputName = 'Voltage';
            obj.ss_model.OutputName = {'Position', 'Velocity', 'Current'};

            %% Two-state model, extracted from the existing full model
            % Full-model indices: theta = 1, wheel speed = 2, current = 3.
            % Reorder the selected states to [current; wheel speed] so the
            % gains match attitude_dynamics without any manual gain swap.
            motorStates = [3 2];
            obj.Am = A_motor(motorStates,motorStates);
            obj.Bm = B_motor(motorStates,:);
            obj.Cm = [0 1];
            obj.Dm = 0;

            obj.motor_ss = ss(obj.Am,obj.Bm,obj.Cm,obj.Dm);
            obj.motor_ss.StateName = {'Current','Velocity'};
            obj.motor_ss.InputName = 'Voltage';
            obj.motor_ss.OutputName = 'Velocity';

        end
    end
end