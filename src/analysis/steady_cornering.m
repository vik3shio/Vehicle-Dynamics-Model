function s = steady_cornering(p, sc, u, delta, x0)
%STEADY_CORNERING  Equilibrium (v' = 0, r' = 0) of the nonlinear bicycle at fixed speed u
%   and constant steer angle delta. Roll and aero are switched off here; use the
%   time-domain simulation (bicycle_nl + simulate_fixed) when they matter.
%   Solved with a damped Newton iteration (finite-difference Jacobian), so no
%   optimisation toolbox is needed. s.converged is false when no equilibrium exists
%   (e.g. the steer angle is beyond the friction limit).
sc.delta   = @(t) delta;
sc.fixed_u = true; sc.roll = false; sc.aero = false;
sc.Mz = @(t) 0; sc.Fx = @(t) 0; sc.wind = @(t) 0;
if nargin < 5 || isempty(x0)
    [A, Bd] = bicycle_linear(p, u);
    z = -A\(Bd*delta);                       % linear-model initial guess
else
    z = x0(:);
end
R = eq_residual(z, u, p, sc);
for it = 1:100
    if norm(R) < 1e-9, break; end
    if ~all(isfinite(R)) || norm(z) > 1e3, z = nan(2,1); break; end   % diverging: no equilibrium
    J = zeros(2);
    for j = 1:2
        h = 1e-7*max(1, abs(z(j)));
        dz = zeros(2,1); dz(j) = h;
        J(:,j) = (eq_residual(z+dz, u, p, sc) - R)/h;
    end
    step = -(J\R);
    lam = 1;
    Rn = eq_residual(z+lam*step, u, p, sc);
    while norm(Rn) >= norm(R) && lam > 1e-6
        lam = lam/2; Rn = eq_residual(z+lam*step, u, p, sc);
    end
    z = z + lam*step; R = Rn;
end
s.u = u; s.delta = delta; s.x = z;
s.v = z(1); s.r = z(2);
s.ay = u*z(2);                                 % steady lateral acceleration (m/s^2)
s.beta = atan2(z(1), u);                       % CG sideslip angle (rad)
s.alf = atan2(z(1) + p.a*z(2), u) - delta;     % front slip angle (rad)
s.alr = atan2(z(1) - p.b*z(2), u);             % rear slip angle (rad)
s.converged = all(isfinite(z)) && norm(R) < 1e-7;
end

function res = eq_residual(z, u, p, sc)
x = [u; z(1); z(2); 0; 0; 0; 0; 0];
xd = bicycle_nl(0, x, p, sc);
res = xd(2:3);
end
