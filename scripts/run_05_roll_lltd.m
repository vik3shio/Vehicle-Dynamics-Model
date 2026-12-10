%% run_05_roll_lltd.m
% Insight: advanced suspension and damping (report: "advanced suspension and damping systems").
% Adds a sprung-mass roll mode (phi, phi_dot) whose roll moment K_phi*phi transfers load
% between the wheels. The front share of roll stiffness (LLTD) decides how much load moves
% on each axle. Magic Formula tires make the peak force concave in load, so transferred
% load reduces total grip. Front vs rear tire utilisation then shows the balance (under/oversteer).
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p0 = vehicle_params(); g = p0.g;
u = 80/3.6; del = 0.02; t_step = 0.5; T = 10; dt = 0.002;

run_case = @(LLTD, Kphi, Cphi) run_roll(p0, u, del, t_step, T, dt, LLTD, Kphi, Cphi);
%% A. LLTD sweep (front share of roll stiffness)
LL = [0.35 0.50 0.65];
RA = cell(numel(LL),1);
for i = 1:numel(LL), RA{i} = run_case(LL(i), p0.Kphi, p0.Cphi); end
%% B. Roll-stiffness sweep (LLTD = 0.5)
KK = [35000 55000 80000];
RB = cell(numel(KK),1);
for i = 1:numel(KK), RB{i} = run_case(0.5, KK(i), p0.Cphi); end
%% C. Roll-damping sweep (overshoot)
CC = [2000 4000 8000];
RC = cell(numel(CC),1);
for i = 1:numel(CC), RC{i} = run_case(0.5, p0.Kphi, CC(i)); end

fprintf('\nA. LLTD sweep at 80 km/h, step steer %.2f rad, roll stiffness %d N m/rad\n', del, p0.Kphi);
fprintf('  LLTD(front) | roll phi_ss (deg) | dFz front (N) | dFz rear (N) | yaw gain r/del | U_front | U_rear | U_f - U_r\n');
TA = []; 
for i = 1:numel(LL)
    r = RA{i};
    fprintf('  %11.2f | %17.2f | %13.0f | %12.0f | %14.2f | %7.3f | %6.3f | %+8.3f\n', LL(i), r.phi_ss_deg, r.dFzf, r.dFzr, r.gain, r.Uf, r.Ur, r.Uf-r.Ur);
    TA = [TA; LL(i), r.phi_ss_deg, r.dFzf, r.dFzr, r.gain, r.Uf, r.Ur, r.Uf-r.Ur]; %#ok<AGROW>
end
writetable(array2table(TA, 'VariableNames', {'LLTD_front','phi_ss_deg','dFz_front_N','dFz_rear_N','yaw_gain','U_front','U_rear','U_front_minus_rear'}), ...
    fullfile(root,'results','data','05_lltd_sweep.csv'));

fprintf('\nB. Roll-stiffness sweep (LLTD = 0.5)\n');
fprintf('  Kphi (N m/rad) | phi_ss (deg) | dFz (N) | yaw gain | U_front | U_rear\n');
TB = [];
for i = 1:numel(KK)
    r = RB{i};
    fprintf('  %14d | %12.2f | %7.0f | %8.2f | %7.3f | %6.3f\n', KK(i), r.phi_ss_deg, r.dFzf, r.gain, r.Uf, r.Ur);
    TB = [TB; KK(i), r.phi_ss_deg, r.dFzf, r.gain, r.Uf, r.Ur]; %#ok<AGROW>
end
writetable(array2table(TB, 'VariableNames', {'Kphi_Nm_per_rad','phi_ss_deg','dFz_front_N','yaw_gain','U_front','U_rear'}), ...
    fullfile(root,'results','data','05_roll_stiffness_sweep.csv'));

fprintf('\nC. Roll damping (LLTD = 0.5, Kphi = %d): overshoot and settling\n', p0.Kphi);
fprintf('  Cphi (N m s/rad) | peak phi (deg) | overshoot %% | settling time (s, 2%%)\n');
for i = 1:numel(CC)
    r = RC{i};
    fprintf('  %16d | %14.2f | %11.1f | %10.2f\n', CC(i), r.phi_peak_deg, r.overshoot_pct, r.t_settle);
end

%% D. Roll mode alone: abrupt lateral acceleration (lane-change snap, pothole, sudden steer)
ay_step = 0.4*g;
K_eff = p0.Kphi - p0.ms*p0.g*p0.hs;
wn = sqrt(K_eff/p0.Ixx);
fprintf('\nD. Roll mode alone, abrupt ay = 0.4 g: natural frequency %.2f rad/s (%.2f Hz)\n', wn, wn/(2*pi));
fprintf('  Cphi (N m s/rad) | zeta | overshoot sim (%%) | overshoot analytic (%%) | settles to 2%% at (s)\n');
figD = figure('Position',[100 100 900 460],'Color','w'); hold on;
for c = [2000 4000 8000]
    zeta = c/(2*sqrt(K_eff*p0.Ixx));
    fdyn = @(tt,x) [x(2); (p0.ms*p0.hs*(ay_step + p0.g*x(1)) - p0.Kphi*x(1) - c*x(2))/p0.Ixx];
    [tt, XX] = simulate_fixed(fdyn, [0;0], 0, 1.5, 1e-4, 'rk4');
    phi_ss = p0.ms*p0.hs*ay_step/K_eff;
    os_sim = 100*(max(XX(:,1)) - phi_ss)/phi_ss;
    os_th  = 100*exp(-zeta*pi/sqrt(1-zeta^2));
    idx = find(abs(XX(:,1) - phi_ss) > 0.02*phi_ss, 1, 'last');
    fprintf('  %16d | %4.2f | %17.1f | %22.1f | %21.2f\n', c, zeta, os_sim, os_th, tt(min(idx+1,numel(tt))));
    plot(tt, rad2deg(XX(:,1)), 'LineWidth', 1.6, 'DisplayName', sprintf('C_\\phi = %d', c));
end
yline(rad2deg(p0.ms*p0.hs*ay_step/K_eff), 'k:', 'DisplayName', 'steady roll');
grid on; xlabel('t (s)'); ylabel('roll angle (deg)'); legend('Location','southeast');
title('Roll mode response to an abrupt 0.4 g lateral acceleration');
exportgraphics(figD, fullfile(root,'results','figures','05_roll_step_damping.png'),'Resolution',150); close(figD);

%% Figures
fig = figure('Position',[100 100 1000 480],'Color','w');
subplot(1,2,1); hold on;
for i = 1:numel(CC), plot(RC{i}.t, rad2deg(RC{i}.phi), 'LineWidth', 1.6, 'DisplayName', sprintf('C_\\phi = %d', CC(i))); end
grid on; xlabel('t (s)'); ylabel('roll angle (deg)'); legend('Location','southeast'); title('Roll response to a 0.02 rad step at 80 km/h');
subplot(1,2,2); hold on;
bar(categorical(string(LL)), [TA(:,6) TA(:,7)]); ylabel('steady tire utilisation (F_y / \mu F_z)');
legend('front axle','rear axle','Location','northwest'); grid on; xlabel('front share of roll stiffness (LLTD)');
title('More front load transfer: front axle works harder');
exportgraphics(fig, fullfile(root,'results','figures','05_roll_and_lltd.png'),'Resolution',150); close(fig);
fprintf('\nWrote results/data/05_*.csv and results/figures/05_roll_and_lltd.png\n');

%% ---- local functions ----
function r = run_roll(p0, u, del, t_step, T, dt, LLTD, Kphi, Cphi)
p = p0;
sc = make_scenario(p,'tire','mf','mu',p0.mu0,'fixed_u',true,'roll',true, ...
    'LLTD',LLTD,'Kphi',Kphi,'Cphi',Cphi,'delta',@(t) del*(t >= t_step));
x0 = [u;0;0;0;0;0;0;0];
[t, X] = simulate_fixed(@(tt,x) bicycle_nl(tt,x,p,sc), x0, 0, T, dt, 'rk4');
phi = X(:,7);
ss = t > T-1;                                      % last second = steady state
phi_ss = mean(phi(ss));
r.t = t; r.phi = phi;
r.phi_ss_deg = rad2deg(phi_ss);
r.dFzf = LLTD*Kphi*phi_ss/p.track;                 % load moved on the front axle (N)
r.dFzr = (1-LLTD)*Kphi*phi_ss/p.track;
r.gain = mean(X(ss,3))/del;                        % yaw gain at steady state
[Uf, Ur] = utilisation(X, t, p, sc);
r.Uf = mean(Uf(ss)); r.Ur = mean(Ur(ss));
pk = max(phi(t > t_step));
r.phi_peak_deg = rad2deg(pk);
r.overshoot_pct = 100*(pk - phi_ss)/abs(phi_ss);
band = abs(phi - phi_ss) > 0.02*abs(phi_ss);
idx = find(band & t > t_step, 1, 'last');
if isempty(idx), r.t_settle = 0; else, r.t_settle = t(min(idx+1,numel(t))) - t_step; end
end

function [Uf, Ur] = utilisation(X, t, p, sc)
n = numel(t); Uf = zeros(n,1); Ur = zeros(n,1);
for k = 1:n
    u = X(k,1); v = X(k,2); r = X(k,3); phi = X(k,7); dl = sc.delta(t(k));
    Trf = sc.LLTD*sc.Kphi*phi/p.track; Trr = (1-sc.LLTD)*sc.Kphi*phi/p.track;
    alf = atan2(v+p.a*r,u) - dl; alr = atan2(v-p.b*r,u);
    Ff = tire_axle_force(alf, p.Fzf0, p.Fzf_ref, Trf, p.Cf, sc, p);
    Fr = tire_axle_force(alr, p.Fzr0, p.Fzr_ref, Trr, p.Cr, sc, p);
    Uf(k) = abs(Ff)/(sc.mu*p.Fzf0);
    Ur(k) = abs(Fr)/(sc.mu*p.Fzr0);
end
end
