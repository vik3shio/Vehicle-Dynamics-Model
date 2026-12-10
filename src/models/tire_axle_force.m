function F = tire_axle_force(alpha, Fz_axle, Fzref_axle, Tr, Calpha_axle, sc, p)
%TIRE_AXLE_FORCE  Lateral force magnitude F of one axle (sum of its two tires).
%   The force acting on the car is -F (opposes slip). Positive alpha -> positive F.
%   Linear model : F = Calpha_axle*alpha (report eq. (1)); stiffness independent of load.
%   Magic Formula: per tire, D = mu*Fz*(1-eps*(Fz/Fzn-1)) uses the ACTUAL load Fz, while
%   B is calibrated once at the REFERENCE load Fzref_axle (p.Fzf_ref / p.Fzr_ref). Therefore
%   the cornering stiffness scales with the actual axle load (approximately proportionally),
%   which is the physical load sensitivity of tires.
%   Tr is the load moved from the inner to the outer tire (N); it is zero without roll.
if strcmp(sc.tire, 'linear')
    F = Calpha_axle*alpha;
    return
end
Fzn    = Fz_axle/2;                   % actual nominal load per tire (N), for D and the load law
Fzref  = Fzref_axle/2;                % reference load per tire (N), for the stiffness calibration
Ca     = Calpha_axle/2;               % reference cornering stiffness per tire (N/rad)
C = p.Cmf; E = p.Ecoef;
B = Ca/(C*p.mu0*Fzref);               % stiffness shape factor, fixed by the reference load
xb = B*alpha;
F = 0;
for s = [-1 1]                        % s = -1 inner/left, +1 outer/right
    Fz = max(Fzn + s*Tr, 0.05*Fzn);
    D  = sc.mu*Fz*max(1 - p.epsMu*(Fz/Fzn - 1), 0.2);
    F  = F + D*sin(C*atan(xb - E*(xb - atan(xb))));
end
end
