function xd = bicycle_nl(t, x, p, sc)
%BICYCLE_NL  Nonlinear 2-DOF bicycle with optional aero, roll/load transfer,
%   Magic Formula tires, road bank, and a direct-yaw-moment input.
%   State x = [u; v; r; psi; X; Y; phi; phid]
%     u   forward speed (m/s)        v   lateral speed (m/s)     r  yaw rate (rad/s)
%     psi heading (rad)              X,Y CG position (m)         phi roll angle (rad, + = roll right)
%     phid roll rate (rad/s)
%   Sign convention: positive r = left turn; positive delta steers left; ay = v' + u r (left +).
u = x(1); v = x(2); r = x(3); psi = x(4); phi = x(7); phid = x(8);
del = sc.delta(t);
Fx  = sc.Fx(t);
Mz  = sc.Mz(t);
wy  = sc.wind(t);

% ---- aerodynamics ----
q = 0.5*p.rho*u^2;
Fd = 0; Fside = 0; Mw = 0;
if sc.aero
    Fd     = q*p.Cd*p.Af;                          % drag (N)
    beta_r = atan2(wy - v, max(u, 0.1));           % relative air yaw angle (rad)
    Fside  = q*p.Af*p.Cyb*beta_r;                  % side force (N), + = toward +y
    Mw     = -p.dcp*Fside;                         % yaw moment from CP behind CG (N m)
end

% ---- load transfer from roll stiffness (elastic) ----
if sc.roll
    Trf = sc.LLTD*sc.Kphi*phi/p.track;             % N, inner->outer on front axle
    Trr = (1-sc.LLTD)*sc.Kphi*phi/p.track;         % N, inner->outer on rear axle
else
    Trf = 0; Trr = 0;
end

% ---- tire slip angles and axle forces (force on car = -F) ----
alf = atan2(v + p.a*r, u) - del;
alr = atan2(v - p.b*r, u);
Fyf = -tire_axle_force(alf, p.Fzf0, p.Fzf_ref, Trf, p.Cf, sc, p);
Fyr = -tire_axle_force(alr, p.Fzr0, p.Fzr_ref, Trr, p.Cr, sc, p);

% ---- equations of motion ----
if sc.fixed_u
    ud = 0;
else
    ud = (Fx - Fd - p.Crr*p.m*p.g - Fyf*sin(del))/p.m + v*r;
end
vd = (Fyf*cos(del) + Fyr + Fside)/p.m - u*r - p.g*sin(sc.bank);
ay = vd + u*r;
rd = (p.a*Fyf*cos(del) - p.b*Fyr + Mz + Mw)/p.Iz;

% ---- kinematics ----
Xd = u*cos(psi) - v*sin(psi);
Yd = u*sin(psi) + v*cos(psi);

% ---- roll dynamics ----
if sc.roll
    phidd = (p.ms*p.hs*(ay + p.g*phi) - sc.Kphi*phi - sc.Cphi*phid)/p.Ixx;
else
    phid = 0; phidd = 0;
end

xd = [ud; vd; rd; r; Xd; Yd; phid; phidd];
end
