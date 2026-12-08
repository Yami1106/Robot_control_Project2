%% Ping motors 11-15 (read-only)
clear all;
port_name = find_port();

root = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(root, 'Communication_Code'));
addpath(fullfile(root, 'project2_windows_patch', 'Communication_Code'), '-begin');
setenv('DXL_SDK_ROOT', 'C:\DynamixelSDK');
run(fullfile(root, 'project2_windows_patch', 'init_libraries.m'));
lib = DX_XM430_W350.LIB_NAME;
if ~libisloaded(lib)
    loadlibrary(lib, 'dynamixel_sdk.h', 'addheader', 'port_handler.h', 'addheader', 'packet_handler.h', ...
                'addheader', 'group_bulk_read.h', 'addheader', 'group_bulk_write.h');
end

port = portHandler(port_name);
packetHandler();
assert(openPort(port), 'Cannot open %s (in use? restart MATLAB / replug).', port_name);
setBaudRate(port, DX_XM430_W350.BAUDRATE);

ids = [11 12 13 14 15];
for id = ids
    model = pingGetModelNum(port, 2.0, id);
    if getLastTxRxResult(port, 2.0) == 0
        fprintf('ID %d: answers (model %d)\n', id, model);
    else
        fprintf('ID %d: NO ANSWER\n', id);
    end
end
closePort(port);
disp('Port closed.');
