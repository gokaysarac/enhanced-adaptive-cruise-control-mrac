%% Enhanced Adaptive Cruise Control - parameters, initial conditions and controller settings
% Run this script before opening or simulating the Simulink models in ../models.
% Values follow the final report (report/final_report.pdf, Sections 3-5).

%% Vehicle (report Section 3.1)
m     = 1500;       % Vehicle mass (kg)
L     = 2.8;        % Wheelbase (m)
a     = 1.3;        % Horizontal distance CoG - front axle (m)
b     = 1.5;        % Horizontal distance CoG - rear axle (m)
h     = 0.6;        % Height of CoG above ground (m)
R_eff = 0.33;       % Effective rolling radius (m)
C_D   = 0.3;        % Aerodynamic drag coefficient
A_f   = 2.5;        % Frontal area (m^2)
I     = 1.2;        % Mass moment of inertia of one wheel (kg*m^2)
k_rr  = 0.015;      % Rolling resistance coefficient
Beta  = 0.5;        % Torque distribution ratio (front/rear)

%% Road (report Sections 3.1 and 3.3)
theta = 5 * pi/180; % Road inclination (rad)
g     = 9.81;       % Gravitational acceleration (m/s^2)
rho   = 1.2;        % Air density (kg/m^3)
m_u   = 0.8;        % Friction coefficient, dry asphalt (reference model)
m_uei = 0.8;        % mu = 0.8
m_ufi = 0.5;        % mu = 0.5
m_uth = 0.3;        % mu = 0.3, slippery road (plant)

%% Initial conditions (report Section 3.2)
% For reference: the models set these values directly in their blocks.
v_x0     = 16;      % Initial plant velocity (m/s)
omega_0  = 45.45;   % Initial wheel angular velocity of the plant (rad/s)
v_ref0   = 10;      % Initial reference-model velocity, MRAC models (m/s)
v_ref0_pid = 8;     % Initial reference-model velocity, PID baseline (m/s)

%% Nominal input
T = 300;            % Nominal drive torque (Nm), used for open-loop tests

%% Linearised plant (report Section 5) - for reference
% Transfer functions v_x(s)/T(s) as used in the "Transfer Fcn (with initial outputs)" blocks.
G_mu08 = tf([0.096 4.557],  [1 95.69 2288 21.65]);   % reference model, mu = 0.8
G_mu05 = tf([0.006 0.78],   [1 5.81 89.8 0.459]);    % mu = 0.5
G_mu03 = tf([0.036 0.6408], [1 35.89 321.9 3.045]);  % mu = 0.3

%% MRAC (report Section 5)
k_p = 1;            % Plant gain used in the MRAC models; only its sign enters the adaptive law: -sgn(k_p)
% Reference input r(t) = 200 + 50*sin(t) and the filter L(s) = 1/(s+1) are set in the models.

%% Projection operator (report Section 5.3, scripts/proj.m)
proj_epsilon = 0.1; % Tolerance of the convex function f(theta)
proj_v_k_theta1      = 4;  % k and theta1:      ||.|| <= 4*sqrt(1.1) = 4.195
proj_v_theta0_theta2 = 1;  % theta0 and theta2: ||.|| <= 1*sqrt(1.1) = 1.048

fprintf('ACC parameters loaded: m = %.0f kg, mu_plant = %.1f, k_p = %g\n', m, m_uth, k_p);
