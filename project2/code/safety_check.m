function [stop, reason, sat_count] = safety_check(q, q_dot, tau, tau_max, sat_count)
% Run-time safety check (every sample).
q_limit   = [1.6; 1.6; 1.6; 1.8];   % joint limits [rad]
q_dot_max = 3.0;                    % max joint speed [rad/s]
sat_max   = 10;                     % samples in a row at the torque limit

at_limit  = abs(tau) >= tau_max - 1e-9;
sat_count = (sat_count + 1) .* at_limit;

stop = true;
if any(~isfinite([q; q_dot; tau]))
    reason = 'NaN/Inf in readings or torque';
elseif any(abs(q) > q_limit)
    reason = sprintf('joint limit: q = %s rad', mat2str(q', 3));
elseif any(abs(q_dot) > q_dot_max)
    reason = sprintf('too fast: q_dot = %s rad/s', mat2str(q_dot', 3));
elseif any(sat_count >= sat_max)
    reason = sprintf('torque stuck at the limit for 0.2 s on joint(s) %s', mat2str(find(sat_count >= sat_max)'));
else
    stop = false;
    reason = '';
end
end
