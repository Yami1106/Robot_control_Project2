function tau = inverse_controller(q, q_dot, q_des, q_dot_des, q_ddot_des, Kp, Kd, p, pf, Ki, e_int)
% Inverse dynamics (computed torque) control:
%   tau = M(q)*(q_ddot_des + Kd*e_dot + Kp*e + Ki*e_int) + C*q_dot + g + Fv*q_dot
%   e_int = integral of e (kept by the caller)
%   error dynamics: e_ddot + Kd*e_dot + Kp*e + Ki*e_int = 0
%   (without Ki: e_ddot + Kd*e_dot + Kp*e = 0)

if nargin < 10, Ki = zeros(4, 1); end
if nargin < 11, e_int = zeros(4, 1); end
Kp = Kp(:); Kd = Kd(:); Ki = Ki(:);   % accept row or column gains

e     = q_des - q;
e_dot = q_dot_des - q_dot;

M = M_fun(q, p);
n = C_fun(q, q_dot, p)*q_dot + G_fun(q, p) + pf.*q_dot;

% y = q_ddot_des + Kd.*e_dot + Kp.*e;                % without integral term
y   = q_ddot_des + Kd.*e_dot + Kp.*e + Ki.*e_int;   % with integral term
tau = M*y + n;
end
