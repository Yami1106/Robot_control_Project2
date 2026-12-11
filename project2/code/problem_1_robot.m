%% Task 1 on the robot: inverse dynamics control
% Gains are loaded from problem_1.m (run problem_1 first).
clc, clear all, close all;
addpath(fullfile(fileparts(mfilename('fullpath')), 'helpers'));
[p, pf] = setup_project2();
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');

%% Gains from the simulation
sim_file = fullfile(data_dir, 'problem_1_sim.mat');
assert(isfile(sim_file), 'Run problem_1.m first.');
% Refuse gains not simulated yet
src = dir(fullfile(fileparts(mfilename('fullpath')), 'problem_1.m'));
assert(dir(sim_file).datenum >= src.datenum, ...
       'problem_1.m was edited after the last simulation: run problem_1 first.');
S = load(sim_file);
Kp = S.Kp;
Kd = S.Kd;
Ki = zeros(4, 1);
if isfield(S, 'Ki'), Ki = S.Ki; end
fprintf('Using Kp = %s, Kd = %s, Ki = %s from problem_1.m\n', mat2str(Kp', 3), mat2str(Kd', 3), mat2str(Ki', 3));
check_gains(Kp, Kd);

%% Settings
t_sample = 0.02;            % control period [s]
tfin     = 10;
pf_ctrl  = zeros(4, 1);     % no viscous friction compensation
tau_max  = [2; 2; 2; 2];    % torque saturation [Nm]

q_start    = [0.1; 0.1; 0.1; 0.0];
q_des      = [0.50; -0.35; 0.30; 0.15];
q_dot_des  = zeros(4, 1);
q_ddot_des = zeros(4, 1);

%% Logs
t = 0:t_sample:tfin;
N = length(t);
time         = zeros(1, N);
dt           = zeros(1, N);   % achieved sample time
q_real       = zeros(4, N);
q_dot_real   = zeros(4, N);
current_real = zeros(4, N);   % [A]
tau_k        = zeros(4, N);   % commanded torque

%% Move to start (position mode), then current mode
robot = robot_start(q_start, p);

%% Control loop
sat_count = zeros(4, 1);
e_int = zeros(4, 1);         % integral of e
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

        if k > 1, h = time(k) - time(k-1); else, h = 0; end
        e_int = e_int + (q_des - q_real(:,k))*h;   % integral of e: e_int += e*h (h = measured sample time)
        tau = inverse_controller(q_real(:,k), q_dot_real(:,k), q_des, q_dot_des, q_ddot_des, Kp, Kd, p, pf_ctrl, Ki, e_int);
        tau = max(min(tau, tau_max), -tau_max);
        tau_k(:, k) = tau;
        % Motor current from torque: I = k*tau [A] (torque_to_current), x1000 -> mA
        robot.writeCurrents(torque_to_current(tau') * 1000);

        % Safety stop
        [stop, reason, sat_count] = safety_check(q_real(:,k), q_dot_real(:,k), tau, tau_max, sat_count);
        if stop
            fprintf(2, 'SAFETY STOP at t = %.2f s: %s\n', time(k), reason);
            break
        end

        while toc < t_sample
        end
        dt(k) = toc;
    end
catch err
    % Save partial log, then stop
    save(fullfile(data_dir, ['problem_1_robot_CRASH_' datestr(now, 'yyyymmdd_HHMMSS') '.mat']), ...
         'k', 'time', 'dt', 'q_real', 'q_dot_real', 'current_real', 'tau_k', 'q_des', 'Kp', 'Kd', 'Ki', 't_sample');
    robot_stop(robot, p);
    rethrow(err);
end
robot_stop(robot, p);

%% Save
n = k;
time = time(1:n); dt = dt(1:n); q_real = q_real(:, 1:n); q_dot_real = q_dot_real(:, 1:n);
current_real = current_real(:, 1:n); tau_k = tau_k(:, 1:n);
fprintf('Mean sample time %.4f s (max %.4f s)\n', mean(dt(dt > 0)), max(dt));

log_file = fullfile(data_dir, ['problem_1_robot_' datestr(now, 'yyyymmdd_HHMMSS') '.mat']);
save(log_file, 'time', 'dt', 'q_real', 'q_dot_real', 'current_real', 'tau_k', ...
     'q_des', 'Kp', 'Kd', 'Ki', 'pf_ctrl', 't_sample');
fprintf('Saved %s\n', log_file);

%% Plots
plot_robot_run(log_file, sim_file);
