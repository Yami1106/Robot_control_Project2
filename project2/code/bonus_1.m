%% Bonus 1 (simulation): workspace control, horizontal circle
clc, clear all, close all;
[p, pf] = setup_project2();

%% Timing
t_sample = 0.01;
tfin = 10;
t = 0:t_sample:tfin;
N = length(t);

%% Gains per workspace coordinate [px py pz phi]
Kp = [45; 25; 50; 100];
Kd = 2*sqrt(Kp);          % critically damped

%% Desired trajectory: circle r = 0.05 m, twice, pitch 45 deg
w = 2*pi/5;
x_des      = @(t) [0.20 + 0.05*cos(w*t);       0.05*sin(w*t);       0.10; pi/4];
x_dot_des  = @(t) [-0.05*w*sin(w*t);           0.05*w*cos(w*t);     0;    0];
x_ddot_des = @(t) [-0.05*w^2*cos(w*t);        -0.05*w^2*sin(w*t);   0;    0];

%% State variables and initial conditions
q     = zeros(4, N+1);
q_dot = zeros(4, N+1);
tau_k = zeros(4, N);
x     = zeros(4, N);
xd    = zeros(4, N);
detJ  = zeros(1, N);
q(:, 1) = [0; 0; 0; pi/4];

%% Main simulation loop
for k = 1:N
    xd(:, k) = x_des(t(k));
    [tau_k(:, k), x(:, k)] = workspace_controller(q(:,k), q_dot(:,k), xd(:,k), ...
                                 x_dot_des(t(k)), x_ddot_des(t(k)), Kp, Kd, p, pf);
    [~, Ja] = workspace_kinematics(q(:,k), q_dot(:,k), p);
    detJ(k) = det(Ja);

    % RK4, torque held over the sample
    h  = t_sample;
    xk = [q(:,k); q_dot(:,k)];
    f = @(s) [ s(5:8);
               M_fun(s(1:4), p) \ (tau_k(:,k) - C_fun(s(1:4), s(5:8), p)*s(5:8) ...
                                   - G_fun(s(1:4), p) - ViscousFriction_fun(s(5:8), pf)) ];
    k1 = f(xk);
    k2 = f(xk + 0.5*h*k1);
    k3 = f(xk + 0.5*h*k2);
    k4 = f(xk + h*k3);
    x_next = xk + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

    q(:, k+1)     = x_next(1:4);
    q_dot(:, k+1) = x_next(5:8);
end
q = q(:, 1:N);  q_dot = q_dot(:, 1:N);
e = xd - x;

%% Results
second = t >= 5;                                         % second revolution
pos_err = vecnorm(e(1:3, :));
fprintf('Position RMSE, 5 <= t <= 10 s: %.2f mm\n', 1000*sqrt(mean(pos_err(second).^2)));
fprintf('min |det(Ja)| = %.2e\n', min(abs(detJ)));

names = {'p_x [m]', 'p_y [m]', 'p_z [m]', '\phi [rad]'};
figure('Name', 'Workspace coordinates');
for i = 1:4
    subplot(2, 2, i); hold on; grid on;
    plot(t, x(i, :), 'b', 'LineWidth', 1.5); plot(t, xd(i, :), 'r--', 'LineWidth', 1.2);
    xlabel('t [s]'); ylabel(names{i}); legend('x', 'x_{des}', 'Location', 'best');
end
sgtitle('Bonus 1: workspace coordinates');

figure('Name', 'Path in x-y plane'); hold on; grid on; axis equal;
plot(x(1, :), x(2, :), 'b', 'LineWidth', 1.5); plot(xd(1, :), xd(2, :), 'r--', 'LineWidth', 1.2);
xlabel('p_x [m]'); ylabel('p_y [m]'); legend('end effector', 'desired circle'); title('Bonus 1: x-y path');

figure('Name', 'Tracking error');
for i = 1:4
    subplot(2, 2, i); plot(t, e(i, :), 'b', 'LineWidth', 1.2); grid on;
    xlabel('t [s]'); ylabel(['e: ' names{i}]);
end
sgtitle('Bonus 1: tracking error');

figure('Name', 'Joints and torques');
subplot(2, 1, 1); plot(t, q, 'LineWidth', 1.2); grid on; ylabel('q [rad]'); legend('q_1', 'q_2', 'q_3', 'q_4');
subplot(2, 1, 2); plot(t, tau_k, 'LineWidth', 1.2); grid on; ylabel('\tau [Nm]'); xlabel('t [s]');
legend('\tau_1', '\tau_2', '\tau_3', '\tau_4');
sgtitle('Bonus 1: joint positions and torques');

figure('Name', 'det(Ja)');
plot(t, detJ, 'LineWidth', 1.5); grid on; xlabel('t [s]'); ylabel('det J_a'); title('Bonus 1: det J_a(q(t))');

data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~isfolder(data_dir), mkdir(data_dir); end
save(fullfile(data_dir, 'bonus_1_sim.mat'), 't', 'q', 'q_dot', 'tau_k', 'x', 'xd', 'e', 'detJ', 'Kp', 'Kd');
