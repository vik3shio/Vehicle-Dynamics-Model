function sc = make_scenario(p, varargin)
%MAKE_SCENARIO  Default scenario (report: step steer, dry road, linear tires, fixed speed).
%   Override any field by name-value pairs, e.g. make_scenario(p,'tire','mf','mu',0.2).
sc.delta   = @(t) 0;                 % steering angle (rad); the report's 0.1 rad step is set explicitly
sc.Fx      = @(t) 0;                 % longitudinal force (N), + drive / - brake
sc.Mz      = @(t) 0;                 % direct yaw-moment command (N m)
sc.wind    = @(t) 0;                 % crosswind speed (m/s), air moving toward +y
sc.bank    = 0;                      % road bank angle (rad), + = higher on the left
sc.mu      = p.mu0;                  % actual peak friction of road/tire
sc.tire    = 'linear';               % 'linear' (report) or 'mf'
sc.fixed_u = true;                   % true = report assumption (constant speed)
sc.aero    = false;                  % include drag and crosswind forces
sc.roll    = false;                  % include roll dynamics and load transfer
sc.LLTD    = p.LLTD;
sc.Kphi    = p.Kphi;
sc.Cphi    = p.Cphi;
for k = 1:2:numel(varargin)
    sc.(varargin{k}) = varargin{k+1};
end
end
