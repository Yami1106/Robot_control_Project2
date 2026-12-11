function robot_stop(robot, p)
% Hold gravity, wait for the user, zero currents, close the port.
try
    readings = robot.getJointsReadings();
    q = deg2rad(readings(1, :))';
    robot.writeCurrents(torque_to_current(G_fun(q, p)') * 1000);
catch
    warning('Robot not answering: skipping the gravity hold.');
end
input('SUPPORT THE ARM, then press Enter to set the currents to zero... ', 's');
try
    robot.writeCurrents([0 0 0 0]);
    disp('Currents set to zero.');
catch
    warning('Could not send zero currents (bus not answering): switch off the arm power.');
end
closePort(robot.port_num);
disp('Port closed.');
end
