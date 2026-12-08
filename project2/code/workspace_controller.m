function [tau, x, e, detJ] = workspace_controller(q, q_dot, x_des, x_dot_des, x_ddot_des, Kp, Kd, p, pf)
% Workspace computed torque control, x = [px py pz phi]:
%   Mt = Ja^-T*M*Ja^-1,  Ct = Ja^-T*(M*d/dt(Ja^-1) + C*Ja^-1),  Nt = Ja^-T*(G + Fv*q_dot)
%   F = Mt*(x_ddot_des + Kd*e_dot + Kp*e) + Ct*x_dot + Nt,   tau = Ja'*F

[x, Ja, Ja_dot] = workspace_kinematics(q, q_dot, p);
x_dot = Ja*q_dot;
e     = x_des - x;
e_dot = x_dot_des - x_dot;

Ja_inv     = inv(Ja);
Ja_inv_dot = -Ja_inv*Ja_dot*Ja_inv;

M = M_fun(q, p);
C = C_fun(q, q_dot, p);
G = G_fun(q, p);

Mt = Ja_inv' * M * Ja_inv;
Ct = Ja_inv' * (M*Ja_inv_dot + C*Ja_inv);
Nt = Ja_inv' * (G + pf.*q_dot);

F   = Mt*(x_ddot_des + Kd.*e_dot + Kp.*e) + Ct*x_dot + Nt;
tau = Ja' * F;
detJ = det(Ja);
end
