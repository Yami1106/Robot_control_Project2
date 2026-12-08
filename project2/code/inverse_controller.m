function tau = inverse_controller(q, q_dot, q_des, q_dot_des, q_ddot_des, Kp, Kd, p, pf)
% Inverse dynamics (computed torque) control:
%   tau = M(q)*(q_ddot_des + Kd*e_dot + Kp*e) + C*q_dot + g + Fv*q_dot
%   error dynamics: e_ddot + Kd*e_dot + Kp*e = 0

e     = q_des - q;
e_dot = q_dot_des - q_dot;

M = M_fun(q, p);
n = C_fun(q, q_dot, p)*q_dot + G_fun(q, p) + pf.*q_dot;

y   = q_ddot_des + Kd.*e_dot + Kp.*e;
tau = M*y + n;
end
