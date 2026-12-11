function plot_results(t, q, q_dot, q_des, tau, name)
% Joint positions, velocities, errors and torques.

e = q_des - q;
data   = {q, q_dot, e, tau};
labels = {'q [rad]', 'q dot [rad/s]', 'e [rad]', '\tau [Nm]'};
titles = {'Joint position', 'Joint velocity', 'Tracking error', 'Control torque'};

for f = 1:4
    figure('Theme', 'light', 'Name', [name ' - ' titles{f}]);
    for i = 1:4
        subplot(2, 2, i); hold on; grid on;
        plot(t, data{f}(i, :), 'b', 'LineWidth', 1.5);
        if f == 1
            plot(t, q_des(i)*ones(size(t)), 'r--', 'LineWidth', 1.2);
            legend('q', 'q_{des}', 'Location', 'best');
        end
        xlabel('t [s]'); ylabel(labels{f});
        title(sprintf('%s, joint %d', titles{f}, i));
    end
    sgtitle(name);
end
end
