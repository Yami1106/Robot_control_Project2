function plot_bonus1_sim(sim_file)
% Bonus 1 simulation plots from bonus_1_sim.mat.
S = load(sim_file);
t = S.t;
names = {'p_x [m]', 'p_y [m]', 'p_z [m]', '\phi [rad]'};

figure('Name', 'Bonus 1 simulation - Workspace coordinates');
for i = 1:4
    subplot(2, 2, i); hold on; grid on;
    plot(t, S.x(i, :), 'b', 'LineWidth', 1.5); plot(t, S.xd(i, :), 'r--', 'LineWidth', 1.2);
    xlabel('t [s]'); ylabel(names{i}); legend('x', 'x_{des}', 'Location', 'best');
end
sgtitle('Bonus 1 simulation: workspace coordinates');

figure('Name', 'Bonus 1 simulation - XY path'); hold on; grid on; axis equal;
plot(S.x(1, :), S.x(2, :), 'b', 'LineWidth', 1.5); plot(S.xd(1, :), S.xd(2, :), 'r--', 'LineWidth', 1.2);
xlabel('p_x [m]'); ylabel('p_y [m]'); legend('end effector', 'desired circle');
title('Bonus 1 simulation: x-y path');

figure('Name', 'Bonus 1 simulation - Tracking error');
for i = 1:4
    subplot(2, 2, i); plot(t, S.e(i, :), 'b', 'LineWidth', 1.2); grid on;
    xlabel('t [s]'); ylabel(['e: ' names{i}]);
end
sgtitle('Bonus 1 simulation: tracking error');

figure('Name', 'Bonus 1 simulation - Joints and torques');
subplot(2, 1, 1); plot(t, S.q, 'LineWidth', 1.2); grid on; ylabel('q [rad]'); legend('q_1', 'q_2', 'q_3', 'q_4');
subplot(2, 1, 2); plot(t, S.tau_k, 'LineWidth', 1.2); grid on; ylabel('\tau [Nm]'); xlabel('t [s]');
legend('\tau_1', '\tau_2', '\tau_3', '\tau_4');
sgtitle('Bonus 1 simulation: joint positions and torques');

figure('Name', 'Bonus 1 simulation - det(Ja)');
plot(t, S.detJ, 'LineWidth', 1.5); grid on; xlabel('t [s]'); ylabel('det J_a');
title('Bonus 1 simulation: det J_a(q(t))');

pos_err = vecnorm(S.e(1:3, :));
fprintf('Bonus 1 simulation (Kp = %s): position RMSE 5-10 s = %.2f mm, min |det(Ja)| = %.2e\n', ...
        mat2str(S.Kp'), 1000*sqrt(mean(pos_err(t >= 5).^2)), min(abs(S.detJ)));
end
