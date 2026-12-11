function port_name = find_port()
% COM port of the U2D2 (the only free serial port).
ports = serialportlist("available");
if numel(ports) == 1
    port_name = char(ports);
    fprintf('Using port %s\n', port_name);
elseif isempty(ports)
    error(['No free serial port. Plug in the U2D2, or restart MATLAB if a ', ...
           'crashed run is still holding the port.']);
else
    error('Several ports available (%s): unplug the others or set the port by hand.', ...
          strjoin(ports, ', '));
end
end
