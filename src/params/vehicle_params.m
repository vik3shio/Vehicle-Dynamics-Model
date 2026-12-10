function p = vehicle_params()
%VEHICLE_PARAMS  Baseline "control car" of the lab report (Table 1) plus extensions.
%   Fields without a tag are the report's own values. Fields tagged [assumed]
%   are NOT in the report; each is justified in docs/INSIGHTS_MAP.md and is
%   varied in the sensitivity study (scripts/run_13_robustness.m).

% ---- report Table 1 (unchanged so the baseline reproduces) ----
p.m    = 1400;          % kg       vehicle mass
p.a    = 1.14;          % m        CG -> front axle
p.b    = 1.33;          % m        CG -> rear axle
p.Cf   = 25000;         % N/rad    front AXLE cornering stiffness
p.Cr   = 21000;         % N/rad    rear AXLE cornering stiffness
p.Iz   = 2420;          % kg m^2   yaw inertia
p.u0   = 75/3.6;        % m/s      forward speed used in the report (75 km/h)
p.del0 = 0.1;           % rad      steering step used in the report

% ---- derived ----
p.L    = p.a + p.b;
p.g    = 9.81;                      % m/s^2
p.Fzf0 = p.m*p.g*p.b/p.L;           % static front AXLE load (N)
p.Fzr0 = p.m*p.g*p.a/p.L;           % static rear AXLE load (N)
p.Fzf_ref = p.Fzf0;                 % reference loads that define the tire stiffness
p.Fzr_ref = p.Fzr0;                 %   calibration (B factor). Never updated for load cases.

% ---- tire (Magic Formula, per tire) [assumed] ----
p.mu0   = 0.85;         % [assumed] reference peak friction, dry asphalt
p.epsMu = 0.10;         % [assumed] load sensitivity of peak friction: D ~ Fz*(1-eps*(Fz/Fzn-1))
p.Cmf   = 1.30;         % [assumed] Magic Formula shape factor C
p.Ecoef = 0.97;         % [assumed] Magic Formula curvature factor E

% ---- body, load transfer, roll [assumed] ----
p.h     = 0.55;         % m        CG height above ground
p.track = 1.50;         % m        track width
p.ms    = 1250;         % kg       sprung mass
p.hs    = 0.45;         % m        sprung-mass CG height above roll axis
p.Ixx   = 600;          % kg m^2   sprung-mass roll inertia
p.Kphi  = 55000;        % N m/rad  total roll stiffness (passive)
p.Cphi  = 4000;         % N m s/rad total roll damping
p.LLTD  = 0.50;         % -        front share of roll stiffness (load-transfer distribution)

% ---- aerodynamics and rolling resistance [assumed] ----
p.rho   = 1.225;        % kg/m^3   air density, sea level, 15 C
p.Cd    = 0.30;         % -        drag coefficient (typical sedan)
p.Af    = 2.2;          % m^2      frontal area
p.Cyb   = 0.8;          % 1/rad    side-force coefficient slope vs air yaw angle
p.dcp   = 0.25;         % m        centre of pressure behind CG (destabilising yaw moment)
p.Crr   = 0.012;        % -        rolling-resistance coefficient
end
