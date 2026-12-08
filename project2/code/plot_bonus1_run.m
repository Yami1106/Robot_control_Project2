function plot_bonus1_run(log_file, sim_file)
% Bonus 1 robot run vs simulation.

L = load(log_file);
S = load(sim_file);
t = L.time - L.time(1);
e = L.xd - L.x;
tau_meas = current_to_torque(L.current_real);
[~, name] = fileparts(log_file);
names = {'p_x [m]', 'p_y [m]', 'p_z [m]', '\phi [rad]'};

figure('Name', [name ' - Workspace coordinates']);
for i = 1:4
    subplot(2, 2, i); hold on; grid on;
    plot(t, L.x(i, :), 'b', 'LineWidth', 1.5);
    plot(t, L.xd(i, :), 'r:', 'LineWidth', 1.2);
    plot(S.t, S.x(i, :), 'g', 'LineWidth', 1.0);
    xlabel('t [s]'); ylabel(names{i}); legend('robot', 'x_{des}', 'simulation', 'Location', 'best');
end
sgtitle(name, 'Interpreter', 'none');

figure('Name', [name ' - XY path']); hold on; grid on; axis equal;
plot(L.x(1, :), L.x(2, :), 'b', 'LineWidth', 1.5);
plot(L.xd(1, :), L.xd(2, :), 'r:', 'LineWidth', 1.2);
plot(S.x(1, :), S.x(2, :), 'g', 'LineWidth', 1.0);
xlabel('p_x [m]'); ylabel('p_y [m]'); legend('robot', 'desired circle', 'simulation');
title(name, 'Interpreter', 'none');

figure('Name', [name ' - Tracking error']);
for i = 1:4
    subplot(2, 2, i); hold on; grid on;
    plot(t, e(i, :), 'b', 'LineWidth', 1.2);
    plot(S.t, S.e(i, :), 'g', 'LineWidth', 1.0);
    xlabel('t [s]'); ylabel(['e: ' names{i}]); legend('robot', 'simulation', 'Location', 'best');
end
sgtitle(name, 'Interpreter', 'none');

figure('Name', [name ' - Joints and torques']);
for i = 1:4
    subplot(2, 4, i); hold on; grid on;
    plot(t, L.q_real(i, :), 'b', 'LineWidth', 1.2); plot(S.t, S.q(i, :), 'g', 'LineWidth', 1.0);
    xlabel('t [s]'); ylabel(sprintf('q_%d [rad]', i));
    subplot(2, 4, 4 + i); hold on; grid on;
    plot(t, L.tau_k(i, :), 'b', 'LineWidth', 1.2); plot(t, tau_meas(i, :), 'm', 'LineWidth', 0.8);
    plot(S.t, S.tau_k(i, :), 'g', 'LineWidth', 1.0);
    xlabel('t [s]'); ylabel(sprintf('\\tau_%d [Nm]', i));
end
legend('robot', 'from current', 'simulation', 'Location', 'best');
sgtitle(name, 'Interpreter', 'none');

figure('Name', [name ' - det(Ja) and sample time']);
subplot(2, 1, 1); hold on; grid on;
plot(t, L.detJ, 'b', 'LineWidth', 1.5); plot(S.t, S.detJ, 'g', 'LineWidth', 1.0);
ylabel('det J_a'); legend('robot', 'simulation');
subplot(2, 1, 2); plot(t, L.dt, '.'); grid on; xlabel('t [s]'); ylabel('dt [s]');
sgtitle(name, 'Interpreter', 'none');

% Position RMSE over the second revolution
pos_rob = vecnorm(e(1:3, :));
pos_sim = vecnorm(S.e(1:3, :));
fprintf('Measured start q0 = %s rad\n', mat2str(L.q_real(:, 1)', 3));
fprintf('Position RMSE 5-10 s: robot %.2f mm, simulation %.2f mm\n', ...
        1000*sqrt(mean(pos_rob(t >= 5).^2)), 1000*sqrt(mean(pos_sim(S.t >= 5).^2)));
fprintf('Final error [px py pz phi] = %s\n', mat2str(e(:, end)', 3));
end
