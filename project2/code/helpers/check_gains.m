function check_gains(Kp, Kd, rho)
% Sanity check of the gains before connecting.
if nargin < 3, rho = 0; end
assert(all(isfinite([Kp; Kd; rho])), 'SAFETY: gains contain NaN/Inf.');
assert(all(Kp > 0) && all(Kd >= 0) && rho >= 0, 'SAFETY: gains must be positive.');
end
