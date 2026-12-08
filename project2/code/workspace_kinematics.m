function [x, Ja, Ja_dot] = workspace_kinematics(q, q_dot, p)
% x = [p_ee; phi], analytic Ja = dx/dq and Ja_dot. p(1:6) = [a0 d1 a1 d2 a2 le]
%   r   = a1*c2 + d2*s2 + a2*c23 + le*c234     (horizontal reach)
%   px  = a0 + c1*r
%   py  = s1*r
%   pz  = d1 - a1*s2 + d2*c2 - a2*s23 - le*s234
%   phi = q2 + q3 + q4                          (gripper pitch)
a0 = p(1); d1 = p(2); a1 = p(3); d2 = p(4); a2 = p(5); le = p(6);

c1 = cos(q(1));           s1 = sin(q(1));
c2 = cos(q(2));           s2 = sin(q(2));
c23 = cos(q(2)+q(3));     s23 = sin(q(2)+q(3));
c234 = cos(sum(q(2:4)));  s234 = sin(sum(q(2:4)));

r  = a1*c2 + d2*s2 + a2*c23 + le*c234;
x  = [a0 + c1*r;  s1*r;  d1 - a1*s2 + d2*c2 - a2*s23 - le*s234;  q(2) + q(3) + q(4)];

% Partial derivatives of r and pz w.r.t. q2, q3, q4
r2 = -a1*s2 + d2*c2 - a2*s23 - le*s234;
r3 = -a2*s23 - le*s234;
r4 = -le*s234;
z2 = -r;
z3 = -a2*c23 - le*c234;
z4 = -le*c234;

Ja = [ -s1*r,  c1*r2,  c1*r3,  c1*r4;
        c1*r,  s1*r2,  s1*r3,  s1*r4;
        0,     z2,     z3,     z4;
        0,     1,      1,      1   ];

if nargout < 3, return; end

% Time derivatives (chain rule)
w1 = q_dot(1);  w2 = q_dot(2);  w23 = q_dot(2) + q_dot(3);  w234 = sum(q_dot(2:4));
r_d  = r2*q_dot(2) + r3*q_dot(3) + r4*q_dot(4);
r2_d = (-a1*c2 - d2*s2)*w2 - a2*c23*w23 - le*c234*w234;
r3_d = -a2*c23*w23 - le*c234*w234;
r4_d = -le*c234*w234;
z2_d = -r_d;
z3_d = a2*s23*w23 + le*s234*w234;
z4_d = le*s234*w234;

Ja_dot = [ -c1*w1*r - s1*r_d,  -s1*w1*r2 + c1*r2_d,  -s1*w1*r3 + c1*r3_d,  -s1*w1*r4 + c1*r4_d;
           -s1*w1*r + c1*r_d,   c1*w1*r2 + s1*r2_d,   c1*w1*r3 + s1*r3_d,   c1*w1*r4 + s1*r4_d;
            0,                  z2_d,                 z3_d,                 z4_d;
            0,                  0,                    0,                    0   ];
end
