function animate_arm(t, q, q_des, p, name)
% Replay the simulated joint motion on the OpenManipulator-X model (URDF + ROBOTIS meshes).
%   t      1xN time [s]
%   q      4xN joint angles [rad]
%   q_des  4x1 desired joint angles [rad]
%   p      model parameters, p(1:6) = [a0 d1 a1 d2 a2 le] link geometry [m]
% Green line: gripper tip path.  Red star: tip position at q_des, x_des = FK(q_des).
% Needs the Robotics System Toolbox; without it a stick model is drawn.

fig = figure('Theme', 'light', 'Name', ['OpenManipulator-X: ' name], 'Color', 'w');
ax = axes('Parent', fig);
step = max(1, round(0.05 / (t(2) - t(1))));   % draw every 0.05 s

use_urdf = ~isempty(which('importrobot'));
if use_urdf
    robot = load_robot();
    qFull = homeConfiguration(robot);
    qFull(:) = 0;
else
    warning('Robotics System Toolbox not found: drawing a stick model.');
end

% Tip positions x(k) = FK(q(k)) and target x_des = FK(q_des)
P_des = arm_points(q_des, p);
x_des = P_des(:, end);
x = zeros(3, numel(t));
for k = 1:numel(t)
    P = arm_points(q(:, k), p);
    x(:, k) = P(:, end);
end

for k = [1:step:numel(t), numel(t)]
    if ~isgraphics(fig), break; end   % window closed: stop
    tic;
    cla(ax);
    if use_urdf
        qFull(1:4) = q(:, k);
        show(robot, qFull, 'Parent', ax, 'PreservePlot', false, 'Frames', 'off', ...
             'Visuals', 'on', 'Collisions', 'off');
    else
        P = arm_points(q(:, k), p);
        plot3(ax, P(1,:), P(2,:), P(3,:), '-o', 'Color', [0 0.45 0.74], ...
              'LineWidth', 4, 'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k');
    end
    hold(ax, 'on');
    plot3(ax, x(1,1:k), x(2,1:k), x(3,1:k), 'Color', [0 0.6 0.4], 'LineWidth', 2);
    plot3(ax, x_des(1), x_des(2), x_des(3), 'rp', 'MarkerSize', 16, 'MarkerFaceColor', 'r');
    hold(ax, 'off');
    axis(ax, 'equal'); axis(ax, [-0.08 0.38 -0.08 0.32 -0.02 0.35]);
    view(ax, 45, 25); grid(ax, 'on');
    xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); zlabel(ax, 'z (m)');
    title(ax, sprintf('OpenManipulator-X | %s | t = %.2f s', name, t(k)));
    drawnow;
    pause(max(0, step*(t(2) - t(1)) - toc));   % about real time
end
if isgraphics(fig), rotate3d(fig, 'on'); end
end

function robot = load_robot()
% URDF from the repo root, STL meshes from project2/meshes
here = fileparts(mfilename('fullpath'));
urdf = fullfile(here, '..', '..', '..', 'open_manipulator_x.urdf');
meshes = fullfile(here, '..', '..', 'meshes');
robot = importrobot(urdf, 'MeshPath', meshes);
robot.DataFormat = 'column';
ee = rigidBody('end_effector');               % tool frame, le = 0.12 m past joint 4 axis
setFixedTransform(ee.Joint, trvec2tform([0.12 0 0]));
addBody(robot, ee, 'link5');
end

function P = arm_points(q, p)
% Joint positions from forward kinematics, 3x6 [base, joint 2, offset corner, joint 3, joint 4, tip]
%   in the arm plane: r (reach from joint 1 axis) and z (height)
%   [x y z] = [a0 + cos(q1)*r, sin(q1)*r, z]
a0 = p(1); d1 = p(2); a1 = p(3); d2 = p(4); a2 = p(5); le = p(6);
s2 = sin(q(2));           c2 = cos(q(2));
s23 = sin(q(2)+q(3));     c23 = cos(q(2)+q(3));
s234 = sin(sum(q(2:4)));  c234 = cos(sum(q(2:4)));

r = [0, 0, d2*s2, d2*s2 + a1*c2, 0, 0];
z = [0, d1, d1 + d2*c2, d1 + d2*c2 - a1*s2, 0, 0];
r(5) = r(4) + a2*c23;   z(5) = z(4) - a2*s23;
r(6) = r(5) + le*c234;  z(6) = z(5) - le*s234;

P = [a0 + cos(q(1))*r;  sin(q(1))*r;  z];
end
