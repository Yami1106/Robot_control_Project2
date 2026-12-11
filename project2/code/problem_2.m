%% Task 2 (simulation): robust control
% Controller uses nominal M(q); plant uses M_scale*M(q).
clc, clear all, close all;
addpath(fullfile(fileparts(mfilename('fullpath')), 'helpers'));
[p, pf] = setup_project2();

%% Timing
t_sample = 0.01;
tfin = 10;
t = 0:t_sample:tfin;
N = length(t);

%% Gains
Kp = [100; 50; 180; 1100];
Kd = [8; 4; 30; 10];
rho     = 5.0;    % size of robust term w [rad/s^2], rho >= ||eta||
epsilon = 0.05;   % boundary layer on ||z||: w linear inside (0.001 chattered on the robot)

%% Inertia mismatch (true M is 20% larger)
M_scale = 1.2;

%% Desired state (constant set point)
q_des      = [0.50; -0.35; 0.30; 0.15];
q_dot_des  = zeros(4, 1);
q_ddot_des = zeros(4, 1);

%% State variables and initial conditions
q     = zeros(4, N+1);
q_dot = zeros(4, N+1);
tau_k = zeros(4, N);
w_k   = zeros(4, N);
q(:, 1)     = [0.1; 0.1; 0.1; 0.0];
q_dot(:, 1) = [0; 0; 0; 0];

%% Main simulation loop
for k = 1:N
    [tau_k(:, k), w_k(:, k)] = robust_controller(q(:,k), q_dot(:,k), q_des, q_dot_des, q_ddot_des, ...
                                                 Kp, Kd, rho, epsilon, p, pf);

    % Plant with the true inertia M_true = M_scale*M(q):
    %   M_true*q_ddot = tau - C(q, q_dot)*q_dot - g(q) - Fv*q_dot
    %   state s = [q; q_dot],  s_dot = f(s) = [q_dot; q_ddot]
    % RK4 over one sample h with tau held constant:
    %   s(k+1) = s(k) + h/6*(k1 + 2*k2 + 2*k3 + k4)
    h  = t_sample;
    xk = [q(:,k); q_dot(:,k)];
    f = @(x) [ x(5:8);
               (M_scale*M_fun(x(1:4), p)) \ (tau_k(:,k) - C_fun(x(1:4), x(5:8), p)*x(5:8) ...
                                             - G_fun(x(1:4), p) - ViscousFriction_fun(x(5:8), pf)) ];
    k1 = f(xk);
    k2 = f(xk + 0.5*h*k1);
    k3 = f(xk + 0.5*h*k2);
    k4 = f(xk + h*k3);
    x_next = xk + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

    q(:, k+1)     = x_next(1:4);
    q_dot(:, k+1) = x_next(5:8);
end

%% Plots
q = q(:, 1:N);  q_dot = q_dot(:, 1:N);
plot_results(t, q, q_dot, q_des, tau_k, 'Task 2: robust control (simulation)');

figure('Theme', 'light', 'Name', 'Robust term w');
plot(t, w_k, 'LineWidth', 1.2); grid on;
xlabel('t [s]'); ylabel('w [rad/s^2]'); legend('w_1', 'w_2', 'w_3', 'w_4');
title('Robust term w');

fprintf('Final error e(tf) = %s rad\n', mat2str(q_des - q(:, end), 3));

% Save (gains used by problem_2_robot.m)
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~isfolder(data_dir), mkdir(data_dir); end
save(fullfile(data_dir, 'problem_2_sim.mat'), 't', 'q', 'q_dot', 'tau_k', 'w_k', 'q_des', 'Kp', 'Kd', ...
     'rho', 'epsilon', 'M_scale');

%% Arm animation (3D model replaying q)
animate_arm(t, q, q_des, p, 'Task 2 (simulation)');
