function plot_robot_run(log_file, sim_file)
% Robot run vs ideal response and simulation.

L = load(log_file);
t   = L.time - L.time(1);
e   = L.q_des - L.q_real;
e0  = e(:, 1);
% Ideal error: e'' + Kd*e' + Kp*e = 0, e(0) = e0, e'(0) = 0
e_ideal = zeros(4, numel(t));
for i = 1:4
    A = [0 1; -L.Kp(i) -L.Kd(i)];
    for k = 1:numel(t)
        x = expm(A*t(k)) * [e0(i); 0];
        e_ideal(i, k) = x(1);
    end
end
tau_meas = current_to_torque(L.current_real);

have_sim = nargin > 1 && isfile(sim_file);
if have_sim
    S = load(sim_file);
    if any(S.Kp ~= L.Kp) || any(S.Kd ~= L.Kd)
        warning('Simulation gains differ from the robot gains: set the same Kp and Kd in the simulation script and rerun it.');
    end
end

data   = {L.q_real, L.q_dot_real, e, L.tau_k};
labels = {'q [rad]', 'q dot [rad/s]', 'e [rad]', '\tau [Nm]'};
titles = {'Joint position', 'Joint velocity', 'Tracking error', 'Torque'};
[~, name] = fileparts(log_file);

for f = 1:4
    figure('Theme', 'light', 'Name', [name ' - ' titles{f}]);
    for i = 1:4
        subplot(2, 2, i); hold on; grid on;
        plot(t, data{f}(i, :), 'b', 'LineWidth', 1.5);
        leg = {'robot'};
        if f == 1
            plot(t, L.q_des(i) - e_ideal(i, :), 'k--', 'LineWidth', 1.2);
            plot(t, L.q_des(i)*ones(size(t)), 'r:', 'LineWidth', 1.2);
            leg = [leg, {'ideal', 'q_{des}'}];
        elseif f == 3
            plot(t, e_ideal(i, :), 'k--', 'LineWidth', 1.2);
            leg = [leg, {'ideal'}];
        elseif f == 4
            plot(t, tau_meas(i, :), 'm', 'LineWidth', 1.0);
            leg = [leg, {'from current'}];
        end
        if have_sim
            sim_data = {S.q, S.q_dot, S.q_des - S.q, S.tau_k};
            plot(S.t, sim_data{f}(i, :), 'Color', [0 0.6 0], 'LineWidth', 1.0);
            leg = [leg, {'simulation'}];
        end
        legend(leg, 'Location', 'best');
        xlabel('t [s]'); ylabel(labels{f});
        title(sprintf('%s, joint %d', titles{f}, i));
    end
    sgtitle(name, 'Interpreter', 'none');
end

figure('Theme', 'light', 'Name', [name ' - sample time']);
plot(t, L.dt, '.'); grid on;
xlabel('t [s]'); ylabel('dt [s]'); title('Achieved sample time');

fprintf('Measured start q0 = %s rad\n', mat2str(L.q_real(:, 1)', 3));
fprintf('RMSE per joint    = %s rad\n', mat2str(sqrt(mean(e.^2, 2))', 3));
fprintf('Final error       = %s rad\n', mat2str(e(:, end)', 3));
end
