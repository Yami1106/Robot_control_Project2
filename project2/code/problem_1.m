%% Task 1 (simulation): inverse dynamics control
clc, clear all, close all;
addpath(fullfile(fileparts(mfilename('fullpath')), 'helpers'));
[p, pf] = setup_project2();

%% Timing
t_sample = 0.01;
tfin = 10;
t = 0:t_sample:tfin;
N = length(t);

%% Gains
Kp = [100; 63.5; 220; 1100];
Kd = [8; 11; 30; 45];%2*sqrt(Kp);
Ki = [1,15,500,850];            % integral gain

%% Desired state (constant set point)
q_des      = [0.50; -0.35; 0.30; 0.15];
q_dot_des  = zeros(4, 1);
q_ddot_des = zeros(4, 1);

%% State variables and initial conditions
q     = zeros(4, N+1);
q_dot = zeros(4, N+1);
tau_k = zeros(4, N);
e_int = zeros(4, 1);         % integral of e
q(:, 1)     = [0.1; 0.1; 0.1; 0.0];
q_dot(:, 1) = [0; 0; 0; 0];

%% Main simulation loop
for k = 1:N
    e_int = e_int + (q_des - q(:,k))*t_sample;   % integral of e: e_int += e*h
    tau_k(:, k) = inverse_controller(q(:,k), q_dot(:,k), q_des, q_dot_des, q_ddot_des, Kp, Kd, p, pf, Ki, e_int);

    % Plant: M(q)*q_ddot = tau - C(q, q_dot)*q_dot - g(q) - Fv*q_dot
    %   state s = [q; q_dot],  s_dot = f(s) = [q_dot; q_ddot]
    % RK4 over one sample h with tau held constant:
    %   s(k+1) = s(k) + h/6*(k1 + 2*k2 + 2*k3 + k4)
    h  = t_sample;
    xk = [q(:,k); q_dot(:,k)];
    f = @(x) [ x(5:8);
               M_fun(x(1:4), p) \ (tau_k(:,k) - C_fun(x(1:4), x(5:8), p)*x(5:8) ...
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
plot_results(t, q, q_dot, q_des, tau_k, 'Task 1: inverse dynamics control (simulation)');
fprintf('Final error e(tf) = %s rad\n', mat2str(q_des - q(:, end), 3));

% Save (gains used by problem_1_robot.m)
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~isfolder(data_dir), mkdir(data_dir); end
save(fullfile(data_dir, 'problem_1_sim.mat'), 't', 'q', 'q_dot', 'tau_k', 'q_des', 'Kp', 'Kd', 'Ki');

%% Arm animation (3D model replaying q)
animate_arm(t, q, q_des, p, 'Task 1 (simulation)');
