%% Bonus 1 on the robot: workspace control, horizontal circle
% Gains are loaded from bonus_1.m (run bonus_1 first).
clc, clear all, close all;
[p, pf] = setup_project2();
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');

%% Gains from the simulation
sim_file = fullfile(data_dir, 'bonus_1_sim.mat');
assert(isfile(sim_file), 'Run bonus_1.m first.');
src = dir(fullfile(fileparts(mfilename('fullpath')), 'bonus_1.m'));
assert(dir(sim_file).datenum >= src.datenum, ...
       'bonus_1.m was edited after the last simulation: run bonus_1 first.');
S = load(sim_file, 'Kp', 'Kd');
Kp = S.Kp;
Kd = S.Kd;
fprintf('Using Kp = %s, Kd = %s from bonus_1.m\n', mat2str(Kp', 3), mat2str(Kd', 3));
check_gains(Kp, Kd);

%% Settings
t_sample = 0.02;            % control period [s]
tfin     = 10;
pf_ctrl  = zeros(4, 1);     % no viscous friction compensation
tau_max  = [2; 2; 2; 2];    % torque saturation [Nm]
det_min  = 5e-4;            % singularity threshold

q_start = [0; 0; 0; pi/4];

% Desired trajectory (same as bonus_1.m)
w = 2*pi/5;
x_des      = @(t) [0.20 + 0.05*cos(w*t);       0.05*sin(w*t);       0.10; pi/4];
x_dot_des  = @(t) [-0.05*w*sin(w*t);           0.05*w*cos(w*t);     0;    0];
x_ddot_des = @(t) [-0.05*w^2*cos(w*t);        -0.05*w^2*sin(w*t);   0;    0];

%% Logs
t = 0:t_sample:tfin;
N = length(t);
time         = zeros(1, N);
dt           = zeros(1, N);   % achieved sample time
q_real       = zeros(4, N);
q_dot_real   = zeros(4, N);
current_real = zeros(4, N);   % [A]
tau_k        = zeros(4, N);   % commanded torque
x            = zeros(4, N);   % [px py pz phi]
xd           = zeros(4, N);
detJ         = zeros(1, N);

%% Move to start (position mode), then current mode
robot = robot_start(q_start, p);

%% Control loop
sat_count = zeros(4, 1);
t0 = tic;
try
    for k = 1:N
        tic
        % deg, deg/s, mA -> rad, rad/s, A
        readings = read_joints(robot);
        time(k)            = toc(t0);
        q_real(:, k)       = deg2rad(readings(1, :))';
        q_dot_real(:, k)   = deg2rad(readings(2, :))';
        current_real(:, k) = readings(3, :)' / 1000;

        tk = time(k) - time(1);
        xd(:, k) = x_des(tk);
        [tau, x(:, k), ~, detJ(k)] = workspace_controller(q_real(:,k), q_dot_real(:,k), xd(:,k), ...
                                         x_dot_des(tk), x_ddot_des(tk), Kp, Kd, p, pf_ctrl);
        if abs(detJ(k)) < det_min
            tau = G_fun(q_real(:,k), p);   % near singularity: gravity only
        end
        tau = max(min(tau, tau_max), -tau_max);
        tau_k(:, k) = tau;
        robot.writeCurrents(torque_to_current(tau') * 1000);

        % Safety stop (incl. singularity)
        [stop, reason, sat_count] = safety_check(q_real(:,k), q_dot_real(:,k), tau, tau_max, sat_count);
        if ~stop && abs(detJ(k)) < det_min
            stop = true;
            reason = sprintf('near singularity: det(Ja) = %.1e', detJ(k));
        end
        if stop
            fprintf(2, 'SAFETY STOP at t = %.2f s: %s\n', tk, reason);
            break
        end

        while toc < t_sample
        end
        dt(k) = toc;
    end
catch err
    save(fullfile(data_dir, ['bonus_1_robot_CRASH_' datestr(now, 'yyyymmdd_HHMMSS') '.mat']), ...
         'k', 'time', 'dt', 'q_real', 'q_dot_real', 'current_real', 'tau_k', 'x', 'xd', 'detJ', 'Kp', 'Kd', 't_sample');
    robot_stop(robot, p);
    rethrow(err);
end
robot_stop(robot, p);

%% Save
n = k;
time = time(1:n); dt = dt(1:n); q_real = q_real(:, 1:n); q_dot_real = q_dot_real(:, 1:n);
current_real = current_real(:, 1:n); tau_k = tau_k(:, 1:n);
x = x(:, 1:n); xd = xd(:, 1:n); detJ = detJ(1:n);
fprintf('Mean sample time %.4f s (max %.4f s)\n', mean(dt(dt > 0)), max(dt));

log_file = fullfile(data_dir, ['bonus_1_robot_' datestr(now, 'yyyymmdd_HHMMSS') '.mat']);
save(log_file, 'time', 'dt', 'q_real', 'q_dot_real', 'current_real', 'tau_k', 'x', 'xd', 'detJ', ...
     'Kp', 'Kd', 'pf_ctrl', 't_sample');
fprintf('Saved %s\n', log_file);

%% Plots
plot_bonus1_run(log_file, sim_file);
