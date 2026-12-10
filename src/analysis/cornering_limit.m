function [ay_max, delta_lim, beta_lim] = cornering_limit(p, sc, u, dmax)
%CORNERING_LIMIT  Largest steady lateral acceleration on the normal-cornering branch.
%   Continues the steady-state equilibrium in steer angle from 0 to dmax and stops at the
%   fold (no equilibrium) or when |beta| exceeds 15 deg (drift). This is the physical
%   steady-state handling limit of the car on a given road; it replaces the report's
%   "1 g" rule of thumb with a limit that the model itself produces.
if nargin < 4, dmax = 0.15; end
dl = linspace(1e-4, dmax, 400);
ay_max = 0; delta_lim = NaN; beta_lim = NaN; x = [];
for k = 1:numel(dl)
    s = steady_cornering(p, sc, u, dl(k), x);
    if ~s.converged || abs(s.beta) > deg2rad(15), break; end
    x = s.x;
    if s.ay > ay_max, ay_max = s.ay; delta_lim = dl(k); beta_lim = s.beta; end
end
end
