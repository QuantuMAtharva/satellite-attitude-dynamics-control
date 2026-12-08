clear;
clc;

% 1. spacecraft parameters

m_sc = 100; % mass (kg)

I_B = [9.8, 0.15, -0.10;
       0.15, 11.20, 0.20;
       -0.10, 0.20, 7.60]; % inertia matrix body frame

I_B_inv = inv(I_B);

% 2. initial and desired attitude
euler_initial_deg = [0;0;0];
euler_final_deg = [35;-30;45];

euler_initial = deg2rad(euler_initial_deg);
euler_final = deg2rad(euler_final_deg);

% scalar-first quaternion [q0; q1; q2; q3]
q_initial = [1;0;0;0];

% desired quaternion
phi   = deg2rad(35);
theta = deg2rad(-30);
psi   = deg2rad(45);

q_ref = [
    cos(phi/2)*cos(theta/2)*cos(psi/2) + sin(phi/2)*sin(theta/2)*sin(psi/2);

    sin(phi/2)*cos(theta/2)*cos(psi/2) - cos(phi/2)*sin(theta/2)*sin(psi/2);

    cos(phi/2)*sin(theta/2)*cos(psi/2) + sin(phi/2)*cos(theta/2)*sin(psi/2);

    cos(phi/2)*cos(theta/2)*sin(psi/2) - sin(phi/2)*sin(theta/2)*cos(psi/2)
    ];

q_ref = q_ref/norm(q_ref);

% 3. initial and desired body rates
omega_initial_deg_s = [0.30; -0.20; 0.25];
omega_final_deg_s = [0;0;0];

omega_initial = deg2rad(omega_initial_deg_s);
omega_final = deg2rad(omega_final_deg_s);

% 4. Reaction Wheel parameters

N_w = 4; % number of reaction wheels

J_w = 6.4e-4; % wheel rotor inertia about spin axis (kg.m^2)

T_w_max = 0.015; % maximum wheel torque (N.m)

wheel_speed_max_rpm = 6000; % maximum wheel speed (rpm)
wheel_speed_max = wheel_speed_max_rpm * 2*pi/60;

wheel_speed_initial_rpm = [1000; -1000; 1000; -1000];

wheel_speed_initial = wheel_speed_initial_rpm * 2*pi/60;

% Initial actual motor torque: **assumed zero**
wheel_torque_initial = zeros(N_w,1);

% 5. Reaction Wheel axis geometry

% Each wheel axis is 54.74 deg from body +Z.
% Azimuths are measured from +X towards +Y.

wheel_tilt = deg2rad(54.74);

wheel_azimuth_deg = [45; 135; 225; 315];
wheel_azimuth = deg2rad(wheel_azimuth_deg);

% Each column is one wheel spin axis expressed in body coordinates.
A = [sin(wheel_tilt)*cos(wheel_azimuth)';
    sin(wheel_tilt)*sin(wheel_azimuth)';
    cos(wheel_tilt)*ones(1,N_w)];

% 6. Motor Dynamics
% transfer function = 1 / (tau_motor * s + 1)
% u_dot = (1/tau_motor) * (u_cmd - u)

tau_motor = 0.05; % first-order motor time constant (s)

% 7. controller / actuator update params

f_control = 10; % update frequency (Hz)
Ts_control = 1/f_control; % update period (s)

% 8. orbit and disturbance params

T_orbit = 5700; % orbit period (s)
omega_orbit = 2*pi/T_orbit; % orbit angular frequency (rad/s)

% Disturbance torque will be implemented as a time-varying
% body-frame input in the simulink model.

% 9. Simulation params

t_slew_max = 90; % max duration (s) allowed for slew + achieving performance targets
t_sim = 300; % specified simulation duration of 300 sec
t_hold = 5700; % one-orbit hold duration (s) after the initial 300 sec sim

t_sim_total = t_sim + t_hold;


% Modern Controller -- LQR
% % State:
% x = [q_error_vector; omega_B]

% Linearized continuous-time dynamics
% q_error_vector_dot = -0.5*omega_B
% omega_dot = inv(I_B)*T_desired

Ac = [zeros(3), -0.5*eye(3);
    zeros(3),  zeros(3)];

Bc = [zeros(3);
    I_B\eye(3)];

% Exact discretization for this linear model
Ad = [eye(3), -0.5*Ts_control*eye(3);
    zeros(3), eye(3)];

Bd = [-0.25*Ts_control^2*(I_B\eye(3));
    Ts_control*(I_B\eye(3))];

% Initial LQR weighting matrices
% Q_LQR = diag([4000 4000 4000 100 100 100]); % converges in 103 sec
% Q_LQR = diag([8000 8000 8000 100 100 100]); % converges in 92 sec
Q_LQR = diag([12000 12000 12000 100 100 100]);
R_LQR = 1e5*eye(3);

% Discrete-time LQR gain
K_LQR = dlqr(Ad, Bd, Q_LQR, R_LQR);

% Wheel failure scenarios
% 0 = nominal, no failure
% 1 = wheel 1 failed
% 2 = wheel 2 failed
% 3 = wheel 3 failed
% 4 = wheel 4 failed
failed_wheel = 0;
% t_fail = 0 --> failed before slew
t_fail = 0;
t_detect = 0;
% before slew metrics via PD control:
% wheel 1 failed --> 97.9s settling time [worst]
% wheel 2 failed --> 86.9s settling time
% wheel 3 failed --> 87.6s settling time
% wheel 4 failed --> 96.7s settling time