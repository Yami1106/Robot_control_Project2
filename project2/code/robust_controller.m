function [tau, w] = robust_controller(q, q_dot, q_des, q_dot_des, q_ddot_des, Kp, Kd, rho, epsilon, p, pf)
% Robust inverse dynamics control
%   tau = M_hat(q)*y + n_hat(q, q_dot)
%   y   = q_ddot_des + Kd*e_dot + Kp*e + w
%   w   = rho*z/||z||          (||z|| >= epsilon)
%   w   = rho*z/epsilon        (||z|| <  epsilon, boundary layer)
%   z   = D'*Q*xi,   xi = [e; e_dot]
%   H'*Q + Q*H = -P,   H = [0 I; -Kp -Kd],   D = [0; I]
%
% Terms
%   q, q_dot      joint angles [rad] and joint velocities [rad/s] (4x1)
%   e     = q_des - q              joint position error
%   e_dot = q_dot_des - q_dot      joint velocity error
%   M_hat(q)      estimated inertia matrix (may differ from the true M(q))
%   n_hat         estimated C(q, q_dot)*q_dot + g(q) + Fv*q_dot
%   y             commanded joint acceleration
%   Kp, Kd        proportional and derivative gains (per joint)
%   eta           acceleration error caused by M_hat ~= M and n_hat ~= n:
%                 q_ddot = y + eta,   eta = (M^-1*M_hat - I)*y + M^-1*(n_hat - n)
%   w             robust term that cancels eta
%   rho           size of w, chosen with rho >= ||eta||
%   epsilon       boundary layer: w becomes linear near z = 0 (no chattering)
%   xi            error state [e; e_dot] (8x1)
%   H             closed-loop error matrix: xi_dot = H*xi + D*(eta - w)
%   D             input matrix [0; I]
%   P             any positive definite matrix (here I)
%   Q             positive definite solution of H'*Q + Q*H = -P
%   z             D'*Q*xi, direction in which w acts
%
% Lyapunov: V = xi'*Q*xi,  V_dot = -xi'*P*xi + 2*z'*(eta - w) < 0 when rho >= ||eta||

e     = q_des - q;              % position error
e_dot = q_dot_des - q_dot;      % velocity error
xi    = [e; e_dot];             % error state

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

M_hat = M_fun(q, p);                                           % estimated M(q)
n_hat = C_fun(q, q_dot, p)*q_dot + G_fun(q, p) + pf.*q_dot;    % estimated C*q_dot + g + Fv*q_dot

y   = q_ddot_des + Kd.*e_dot + Kp.*e + w;   % commanded acceleration
tau = M_hat*y + n_hat;                      % joint torques [Nm]
end
