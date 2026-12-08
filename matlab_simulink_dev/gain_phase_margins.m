%% PD Controller - Per-axis Stability Margins
% Includes 10 Hz zero-order hold and 0.05 s motor lag

kp = 0.23;
kd = 1.50;

Ts = Ts_control;
tau = tau_motor;

axisNames = {'Roll (X)', 'Pitch (Y)', 'Yaw (Z)'};

for i = 1:3

    % Effective inertia about this axis
    I = I_B(i,i);

    % States:
    % x = [quaternion_error_component;
    %      body_rate;
    %      achieved_body_torque]
    %
    % Small-error linearized dynamics

    Ac = [0  -0.5   0;
        0   0     1/I;
        0   0    -1/tau];

    Bc = [0; 0; 1/tau];

    % Outputs: quaternion error and angular rate
    Cc = [1 0 0;
        0 1 0];

    Dc = zeros(2,1);

    % Exact ZOH discretization
    Gc = ss(Ac, Bc, Cc, Dc);
    Gd = c2d(Gc, Ts, 'zoh');

    % Controller sign accounts for quaternion-error convention
    % T_desired = kp*q_error - kd*omega
    % Negative feedback loop L = C*Gd
    L = [-kp kd] * Gd;

    % Classical gain and phase margins
    S = allmargin(L);

    fprintf('\n--- %s ---\n', axisNames{i});
    fprintf('Gain margins (dB):\n');
    disp(20*log10(S.GainMargin));

    fprintf('Phase margins (deg):\n');
    disp(S.PhaseMargin);

    fprintf('Nominal closed-loop stable: %d\n', S.Stable);

    % Bode margin plot
    figure;
    margin(L);
    grid on;
    title(['PD Stability Margins - ', axisNames{i}]);

end