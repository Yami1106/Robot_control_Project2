function [tau, w] = robust_controller(q, q_dot, q_des, q_dot_des, q_ddot_des, Kp, Kd, rho, epsilon, p, pf)
% Robust inverse dynamics control:
%   tau = M_hat*y + n_hat,   y = q_ddot_des + Kd*e_dot + Kp*e + w
%   w = rho*z/||z||,   z = D'*Q*xi,   xi = [e; e_dot]
%   H'*Q + Q*H = -P,   H = [0 I; -Kp -Kd],   D = [0; I]

e     = q_des - q;
e_dot = q_dot_des - q_dot;
xi    = [e; e_dot];

% Solve H'*Q + Q*H = -P via vec(A*Q*B) = kron(B', A)*vec(Q)
I4 = eye(4);
H  = [zeros(4) I4; -diag(Kp) -diag(Kd)];
D  = [zeros(4); I4];
P  = eye(8);
A  = kron(eye(8), H') + kron(H', eye(8));
Q  = reshape(A \ (-P(:)), 8, 8);

% Robust term with boundary layer epsilon
z = D'*Q*xi;
if norm(z) > epsilon
    w = rho * z / norm(z);
else
    w = rho * z / epsilon;
end

M_hat = M_fun(q, p);
n_hat = C_fun(q, q_dot, p)*q_dot + G_fun(q, p) + pf.*q_dot;

y   = q_ddot_des + Kd.*e_dot + Kp.*e + w;
tau = M_hat*y + n_hat;
end
