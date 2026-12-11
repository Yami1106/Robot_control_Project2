function tau = inverse_controller(q, q_dot, q_des, q_dot_des, q_ddot_des, Kp, Kd, p, pf, Ki, e_int)
% Inverse dynamics (computed torque) control
%   tau = M(q)*y + n(q, q_dot)
%   y   = q_ddot_des + Kd*e_dot + Kp*e + Ki*e_int
%   n   = C(q, q_dot)*q_dot + g(q) + Fv*q_dot
%
% Terms
%   q, q_dot      joint angles [rad] and joint velocities [rad/s] (4x1)
%   q_des, q_dot_des, q_ddot_des   desired angle, velocity, acceleration
%   e     = q_des - q              joint position error
%   e_dot = q_dot_des - q_dot      joint velocity error
%   e_int = integral of e dt       (accumulated by the calling script)
%   M(q)          4x4 inertia matrix (symmetric, positive definite)
%   C(q, q_dot)   4x4 Coriolis and centrifugal matrix
%   g(q)          4x1 gravity torque vector
%   Fv*q_dot      viscous friction torque, Fv = diag(pf)
%   n(q, q_dot)   all non-inertial torques: C*q_dot + g + Fv*q_dot
%   y             commanded joint acceleration
%   Kp, Kd, Ki    proportional, derivative and integral gains (per joint)
%   p             identified model parameters (lengths, masses, inertias)
%
% Substituting tau into M*q_ddot + n = tau gives q_ddot = y, so the error obeys
%   e_ddot + Kd*e_dot + Kp*e + Ki*e_int = 0
%   (Ki = 0: e_ddot + Kd*e_dot + Kp*e = 0, critically damped when Kd = 2*sqrt(Kp))

if nargin < 10, Ki = zeros(4, 1); end
if nargin < 11, e_int = zeros(4, 1); end
Kp = Kp(:); Kd = Kd(:); Ki = Ki(:);   % accept row or column gains

e     = q_des - q;              % position error
e_dot = q_dot_des - q_dot;      % velocity error

M = M_fun(q, p);                                           % M(q)
n = C_fun(q, q_dot, p)*q_dot + G_fun(q, p) + pf.*q_dot;    % C*q_dot + g + Fv*q_dot

% y = q_ddot_des + Kd.*e_dot + Kp.*e;                % without integral term
y   = q_ddot_des + Kd.*e_dot + Kp.*e + Ki.*e_int;   % with integral term
tau = M*y + n;                                      % joint torques [Nm]
end
