%% run_11_monte_carlo.m
% Insight: robustness to parameter uncertainty (master's: control, estimation, planning under
% uncertainty). The report's parameters (mass, tire stiffness, CG, friction, aero side force) are
% estimates, not measurements. This script samples them jointly (Monte Carlo) and perturbs them one
% at a time (tornado), then reports how far the outputs move.
% Outputs:
%   critical speed (linear model): Inf when a*Cf - b*Cr <= 0 (understeer, no critical speed);
%   friction-limited lateral acceleration with the MF tire: dry 80 km/h, ice 60 km/h
%       (NaN when cornering_limit finds no steady normal-cornering solution);
%   crosswind drift: 9 m/s crosswind at 100 km/h for 10 s, linear tires (as in run_04).
% Ranges: mass +/-5%, Cf and Cr each +/-20%, CG a +/-0.10 m (L fixed), dry mu +/-10%, ice mu +/-20%,
% Cyb +/-25%, dcp +/-0.10 m. Iz scales with mass. Stiffness load-dependence is studied in run_01.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p0 = vehicle_params(); g = p0.g;
N = 120; rng(11);

% ---- nominal ----
nom = case_outputs_factors(p0, nominal_factors());
fprintf('nominal: u_c = %.1f km/h | ay dry 80 = %.2f g | ay ice 60 = %.2f g | drift = %.2f m\n', ...
    nom.uc, nom.ay_dry80, nom.ay_ice60, nom.drift);
fprintf('nominal stability margin a*Cf - b*Cr = %.0f N (positive = oversteer, critical speed exists)\n', ...
    p0.a*p0.Cf - p0.b*p0.Cr);

% ---- Monte Carlo (joint sampling) ----
U = @(lo,hi) lo + (hi-lo)*rand;
MC = zeros(N, 4);
for i = 1:N
    f = [U(0.95,1.05), U(0.8,1.2), U(0.8,1.2), U(-0.1,0.1), U(0.75,1.25), U(-0.1,0.1), U(0.9,1.1), U(0.8,1.2)];
    o = case_outputs_factors(p0, f);
    MC(i,:) = [o.uc, o.ay_dry80, o.ay_ice60, o.drift];
end
writetable(array2table(MC, 'VariableNames', {'u_c_kmh','ay_dry80_g','ay_ice60_g','drift_10s_m'}), ...
    fullfile(root,'results','data','11_monte_carlo_draws.csv'));
fprintf('\nMonte Carlo, N = %d joint draws\n', N);
fprintf('understeering draws (no critical speed): %d of %d\n', sum(isinf(MC(:,1))), N);
fprintf('no steady normal-cornering solution: dry %d, ice %d\n', sum(isnan(MC(:,2))), sum(isnan(MC(:,3))));
lbl = {'critical speed (km/h)','ay dry 80 km/h (g)','ay ice 60 km/h (g)','drift 10 s (m)'};
nv = [nom.uc, nom.ay_dry80, nom.ay_ice60, nom.drift];
fprintf('%-22s %9s %9s %9s %9s %9s %6s\n', 'output', 'nominal', 'mean', 'std', 'p5', 'p95', 'n');
for j = 1:4
    x = MC(:,j); x = x(isfinite(x));
    fprintf('%-22s %9.2f %9.2f %9.2f %9.2f %9.2f %6d\n', lbl{j}, nv(j), mean(x), std(x), ...
        prctile(x,5), prctile(x,95), numel(x));
end

% ---- tornado (one parameter at a time) ----
names = {'mass (+/-5 pct)', 'Cf (+/-20 pct)', 'Cr (+/-20 pct)', 'CG a (+/-0.10 m)', 'Cyb (+/-25 pct)', ...
         'dcp (+/-0.10 m)', 'dry mu (+/-10 pct)', 'ice mu (+/-20 pct)'};
lo = [0.95 0.80 0.80 -0.10 0.75 -0.10 0.90 0.80];
hi = [1.05 1.20 1.20  0.10 1.25  0.10 1.10 1.20];
TR = zeros(numel(names), 8);
for i = 1:numel(names)
    f1 = nominal_factors(); f1(i) = lo(i);
    f2 = nominal_factors(); f2(i) = hi(i);
    if i == 4 || i == 6, f1(i) = lo(i); f2(i) = hi(i); end
    o1 = case_outputs_factors(p0, f1);
    o2 = case_outputs_factors(p0, f2);
    TR(i,:) = [o1.uc, o2.uc, o1.ay_dry80, o2.ay_dry80, o1.ay_ice60, o2.ay_ice60, o1.drift, o2.drift];
end
[~, ord] = sort(abs(TR(:,6) - TR(:,5)), 'descend');
TT = array2table(TR(ord,:), 'VariableNames', {'uc_lo_kmh','uc_hi_kmh','ay_dry_lo_g','ay_dry_hi_g', 'ay_ice_lo_g','ay_ice_hi_g','drift_lo_m','drift_hi_m'}, 'RowNames', names(ord)');
fprintf("\nTornado, sorted by effect on the ice limit (rows) - low and high settings:\n");
disp(TT);
writetable(TT, fullfile(root,'results','data','11_tornado.csv'), 'WriteRowNames', true);

% ---- figure ----
fig = figure('Position',[100 100 1150 720],'Color','w');
subplot(2,2,1);
x = MC(isfinite(MC(:,1)),1); histogram(x, 20, 'FaceColor',[0.3 0.5 0.8]); hold on;
xline(nom.uc, 'k-', 'LineWidth', 1.5); grid on; xlabel('critical speed u_c (km/h)'); ylabel('draws');
title(sprintf('Critical speed (%d of %d draws understeer)', sum(isinf(MC(:,1))), N));
subplot(2,2,2);
x = MC(isfinite(MC(:,2)),2); histogram(x, 20, 'FaceColor',[0.3 0.5 0.8]); hold on;
xline(nom.ay_dry80, 'k-', 'LineWidth', 1.5); grid on; xlabel('lateral acceleration limit (g)'); ylabel('draws');
title('Dry, 80 km/h (MF tire)');
subplot(2,2,3);
x = MC(isfinite(MC(:,3)),3); histogram(x, 20, 'FaceColor',[0.3 0.5 0.8]); hold on;
xline(nom.ay_ice60, 'k-', 'LineWidth', 1.5); grid on; xlabel('lateral acceleration limit (g)'); ylabel('draws');
title('Ice, 60 km/h (MF tire)');
subplot(2,2,4); hold on;
n = numel(ord);
for kk = 1:n
    k = ord(kk); y = n + 1 - kk;                     % largest effect at the top
    plot([TR(k,5) TR(k,6)] - nom.ay_ice60, [y y], "-", "Color",[0.85 0.4 0.3], "LineWidth", 8);
end
set(gca, 'YTick', 1:n, 'YTickLabel', names(fliplr(ord)));
xline(0, 'k-'); grid on; ylim([0 numel(ord)+1]);
xlabel('change in ice lateral acceleration limit (g)'); title('Tornado: ice limit, one at a time');
exportgraphics(fig, fullfile(root,'results','figures','11_monte_carlo.png'),'Resolution',150);
close(fig);
fprintf('\nWrote results/data/11_monte_carlo_draws.csv, 11_tornado.csv, results/figures/11_monte_carlo.png\n');

%% ================= local functions =================
function f = nominal_factors()
f = [1 1 1 0 1 0 1 1];
end

function s = fmt_inf(v)
if isinf(v), s = 'understeer'; else, s = sprintf('%.1f', v); end
end

function o = case_outputs_factors(p0, f)
% f = [mass, Cf, Cr, CG shift a (m), Cyb, dcp shift (m), dry mu factor, ice mu factor]
p = p0; L = p0.a + p0.b;
p.m = p0.m*f(1);
p.Cf = p0.Cf*f(2); p.Cr = p0.Cr*f(3);
p.a = p0.a + f(4); p.b = L - p.a;
p.Iz = p0.Iz*f(1);
p.Fzf0 = p.m*p0.g*p.b/L; p.Fzr0 = p.m*p0.g*p.a/L;
p.Cyb = p0.Cyb*f(5); p.dcp = p0.dcp + f(6);
mu_dry = 0.85*f(7); mu_ice = 0.20*f(8);
if p.a*p.Cf - p.b*p.Cr <= 0
    o.uc = Inf;
else
    o.uc = critical_speed(p)*3.6;
end
[a1,~,~] = cornering_limit(p, make_scenario(p,'tire','mf','mu',mu_dry), 80/3.6, 0.2);
[a2,~,~] = cornering_limit(p, make_scenario(p,'tire','mf','mu',mu_ice), 60/3.6, 0.2);
o.ay_dry80 = ifelse_nan(a1)/p0.g; o.ay_ice60 = ifelse_nan(a2)/p0.g;
sc = make_scenario(p,'tire','linear','fixed_u',true,'aero',true,'wind',@(t) 9,'delta',@(t) 0);
[~, X] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc), [100/3.6;0;0;0;0;0;0;0], 0, 10, 0.01, 'rk4');
o.drift = X(end,6);
end

function v = ifelse_nan(a)
if a > 0, v = a; else, v = NaN; end
end
