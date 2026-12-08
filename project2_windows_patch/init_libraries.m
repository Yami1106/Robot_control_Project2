% Windows 64-bit DYNAMIXEL SDK setup. Does not command motors.
assert(ispc && strcmp(computer('arch'),'win64'), 'Requires 64-bit Windows MATLAB.');
dynamixel_library_path = getenv('DXL_SDK_ROOT');
if isempty(dynamixel_library_path)
    dynamixel_library_path = 'C:\DynamixelSDK';
end
sdkBin = fullfile(dynamixel_library_path,'c','build','win64','output');
assert(isfile(fullfile(sdkBin,'dxl_x64_c.dll')), 'Windows SDK DLL missing: %s',sdkBin);
assert(isfolder(fullfile(dynamixel_library_path,'matlab')), 'SDK MATLAB folder missing.');
assert(isfolder(fullfile(dynamixel_library_path,'c','include')), 'SDK headers missing.');
addpath(genpath(fullfile(dynamixel_library_path,'c','include')));
addpath(sdkBin);
addpath(genpath(fullfile(dynamixel_library_path,'matlab')));
setenv('PATH',[sdkBin pathsep getenv('PATH')]);
disp('Windows SDK paths configured. No motor commands sent.');
