function readings = read_joints(robot)
% getJointsReadings with retries (bus drops packets).
waits = [0.005 0.01 0.02 0.05];   % pause before each retry [s]
for attempt = 1:numel(waits) + 1
    try
        readings = robot.getJointsReadings();
        if attempt > 1
            fprintf('Read succeeded on try %d.\n', attempt);
        end
        return
    catch err
        if attempt > numel(waits)
            rethrow(err);
        end
        clearPort(robot.port_num);
        pause(waits(attempt));
    end
end
end
