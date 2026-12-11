function robot = robot_start(q_start, p)
% Connect, move to q_start in position mode, switch to current mode.

%% Windows connection (patched classes first on the path)
root = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(root, 'Communication_Code'));
addpath(fullfile(root, 'project2_windows_patch', 'Communication_Code'), '-begin');
setenv('DXL_SDK_ROOT', 'C:\DynamixelSDK');
setenv('DXL_PORT', find_port());
run(fullfile(root, 'project2_windows_patch', 'init_libraries.m'));

%% Move to start configuration
robot = Robot();
robot.writeMode('p');
robot.writeTime(3);                    % 3 s move
robot.writeMotorState(true);
robot.writeJoints(rad2deg(q_start(:)'));
pause(3.5);

readings = read_joints(robot);
q = deg2rad(readings(1, :))';
fprintf('Measured start configuration: %s rad\n', mat2str(q', 3));

%% Switch to current mode
input('SUPPORT THE ARM by hand, then press Enter to switch to current mode... ', 's');
robot.writeMode('c');
% Goal current resets to 0 on torque enable: hold gravity now
robot.writeCurrents(torque_to_current(G_fun(q, p)') * 1000);
end
