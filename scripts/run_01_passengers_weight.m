%% run_01_passengers_weight.m
% Insight: passengers, payload and weight distribution (report Sec. 4 "future applications").
% Each case changes mass, CG position and yaw inertia (parallel-axis theorem), and the
% axle loads. The key modelling question is how cornering stiffness follows the axle load:
%   k = 0    : stiffness fixed (report assumption)
%   k = 0.8  : stiffness ~ load^0.8 (partly load sensitive)
%   k = 1    : stiffness proportional to load (physical upper bound for moderate loads)
% The Magic Formula tire of bicycle_nl already implements the load law (k ~ 1).
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p0 = vehicle_params(); L = p0.L; g = p0.g;

% name, added mass (kg), axle distance of the added mass from the front axle (m)
cases = {
  'Driver only (report)',              0,    0;
  '2 rear passengers (+150 kg)',     150,  2.6;
  '50 kg luggage in trunk (+50 kg)',  50,  3.2;
  '2 front passengers (+150 kg)',    150,  0.9;
  'EV battery pack (+300 kg, floor)',300,  1.4;
  'Lightweight (-150 kg, Iz scaled)',-150, NaN;
  'Nose-heavy (+50 kg at front)',     50,  0.5 };
nC = size(cases,1);
u100 = 100/3.6;
kList = [0 0.8 1];

rows = cell(nC,1);
fprintf('%-34s %6s %6s %6s %7s | u_c km/h (k=0 / 0.8 / 1) | MF ay_max @100 (g) | MF ay_max @60 (g)\n', ...
    'case','m','a','b','Iz');
for c = 1:nC
    p = load_case(p0, cases{c,2}, cases{c,3});
    ucs = zeros(1,numel(kList));
    for j = 1:numel(kList)
        q = p;
        q.Cf = p0.Cf*(p.Fzf0/p0.Fzf0)^kList(j);      % stiffness follows axle load^k
        q.Cr = p0.Cr*(p.Fzr0/p0.Fzr0)^kList(j);
        uc = critical_speed(q);
        ucs(j) = uc*3.6;
    end
    sc = make_scenario(p,'tire','mf','mu',p0.mu0);
    [ay100,~,~] = cornering_limit(p, sc, u100, 0.15);
    [ay60,~,~]  = cornering_limit(p, sc, 60/3.6, 0.15);
    K = p.m*(p.b*p.Cr - p.a*p.Cf)/(L*p.Cf*p.Cr);
    rows{c} = {cases{c,1}, p.m, p.a, p.b, p.Iz, p.Fzf0, p.Fzr0, ucs(1), ucs(2), ucs(3), ay100/g, ay60/g};
    fprintf('%-34s %6.0f %6.3f %6.3f %7.0f | %8s / %8s / %8s | %9.2f | %9.2f\n', cases{c,1}, p.m, p.a, p.b, p.Iz, ...
        fmt_uc(ucs(1)), fmt_uc(ucs(2)), fmt_uc(ucs(3)), ay100/g, ay60/g);
end
T = cell2table(vertcat(rows{:}), 'VariableNames', {'case','m_kg','a_m','b_m','Iz_kgm2','Fzf_N','Fzr_N', ...
    'uc_kmh_k0','uc_kmh_k08','uc_kmh_k1','ay_max_100kmh_g','ay_max_60kmh_g'});
writetable(T, fullfile(root,'results','data','01_passenger_weight_cases.csv'));

%% Figure: steady yaw gain vs speed for the physical load law (k = 1) and the report (k = 0)
us = linspace(20, 260, 500)/3.6;
fig = figure('Position',[100 100 1000 480],'Color','w');
cols = lines(nC);
for panel = 1:2
    subplot(1,2,panel); hold on;
    kk = [0 1]; kk = kk(panel);
    for c = 1:nC
        p = load_case(p0, cases{c,2}, cases{c,3});
        p.Cf = p0.Cf*(p.Fzf0/p0.Fzf0)^kk; p.Cr = p0.Cr*(p.Fzr0/p0.Fzr0)^kk;
        gain = nan(size(us));
        for j = 1:numel(us)
            [A,Bd] = bicycle_linear(p, us(j));
            if max(real(eig(A))) < 0
                xss = -A\Bd; gain(j) = xss(2);
            end
        end
        gain(gain > 20 | gain < -20) = NaN;
        plot(us*3.6, gain, 'LineWidth', 1.6, 'Color', cols(c,:));
    end
    grid on; xlabel('speed (km/h)'); ylabel('steady yaw gain r/\delta (1/s), stable speeds only');
    ylim([0 20]);
    title(sprintf('k = %d: %s', kk, ternary(kk==0,'stiffness fixed (report)','stiffness ~ load')));
end
legend(cases(:,1), 'Location','northeastoutside', 'Interpreter','none', 'FontSize', 8);
exportgraphics(fig, fullfile(root,'results','figures','01_yaw_gain_vs_speed.png'),'Resolution',150); close(fig);
fprintf('\nWrote results/data/01_passenger_weight_cases.csv and results/figures/01_yaw_gain_vs_speed.png\n');

%% ---- local helpers ----
function p = load_case(p0, dm, xp)
%LOAD_CASE  Update mass, CG, yaw inertia and static axle loads for an added mass dm at xp.
L = p0.L;
p = p0;
if isnan(xp)                                   % lightweight: remove mass, scale Iz with mass
    p.m = p0.m + dm; p.Iz = p0.Iz*p.m/p0.m;
else
    m_new = p0.m + dm;
    a_new = (p0.m*p0.a + dm*xp)/m_new;         % new CG from front axle
    p.Iz  = p0.Iz + p0.m*(a_new-p0.a)^2 + dm*(xp-a_new)^2;
    p.m = m_new; p.a = a_new; p.b = L - a_new;
end
p.Fzf0 = p.m*p.g*p.b/L; p.Fzr0 = p.m*p.g*p.a/L;
end

function s = fmt_uc(uc)
if isfinite(uc), s = sprintf('%.1f', uc); else, s = 'none'; end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
