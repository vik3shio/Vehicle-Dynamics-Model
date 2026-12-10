%% run_02_friction_limit.m
% Insight: tire material (summer vs winter compound) and road condition (dry, wet, snow, ice).
% For each surface/compound the steady-state cornering limit is found from the nonlinear
% bicycle with Magic Formula tires (cornering_limit). Output: lateral-acceleration limit,
% minimum radius at each speed, and the maximum speed through a 50/100/150 m bend.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); g = p.g;
cases = {'dry','summer'; 'dry','winter'; 'wet','summer'; 'wet','winter'; ...
         'snow','summer'; 'snow','winter'; 'ice','summer'; 'ice','winter'};
kmh = 10:10:120;
nC = size(cases,1);
ay = nan(nC, numel(kmh)); mu = zeros(nC,1);
for c = 1:nC
    mu(c) = road_condition(cases{c,1}, cases{c,2});
    sc = make_scenario(p,'tire','mf','mu',mu(c));
    for j = 1:numel(kmh)
        ay(c,j) = cornering_limit(p, sc, kmh(j)/3.6, 0.2);
    end
end
Rmin = (kmh/3.6).^2 ./ ay;                          % minimum radius (m) for each speed
labels = strcat(cases(:,1), '-', cases(:,2));

fprintf('\nSteady-state cornering limit ay_max (g), normal-cornering branch, MF tires\n');
fprintf('%-14s %6s |', 'surface', 'mu');
for j = [3 5 7 9 11 12], fprintf(' %5d', kmh(j)); end; fprintf('  (km/h)\n');
for c = 1:nC
    fprintf('%-14s %6.2f |', labels{c}, mu(c));
    for j = [3 5 7 9 11 12], fprintf(' %5.2f', ay(c,j)/g); end; fprintf('\n');
end

% maximum speed through a bend of radius R: largest speed with Rmin(u) <= R (speed grid)
Rlist = [50 100 150];
vmax = nan(nC, numel(Rlist));
for c = 1:nC
    for r = 1:numel(Rlist)
        ok = find(Rmin(c,:) <= Rlist(r) & isfinite(Rmin(c,:)), 1, 'last');
        if ~isempty(ok), vmax(c,r) = kmh(ok); end
    end
end
fprintf('\nMaximum speed through a bend (km/h), from the model limit (10 km/h grid)\n');
fprintf('%-14s %8s %8s %8s %12s\n', 'surface', 'R=50 m', 'R=100 m', 'R=150 m', 'point-mass mu*g check');
for c = 1:nC
    % point-mass upper bound for R=100 m: v = sqrt(mu*g*R)
    fprintf('%-14s %8s %8s %8s %12.0f\n', labels{c}, fmt(vmax(c,1)), fmt(vmax(c,2)), fmt(vmax(c,3)), 3.6*sqrt(mu(c)*g*100));
end

% the report's "97 km/h safe speed at 1 g" compared with the model's dry limit at 97 km/h
ay97 = cornering_limit(p, make_scenario(p,'tire','mf','mu',p.mu0), 97/3.6, 0.2);
fprintf('\nreport check: at 97 km/h the dry summer limit is %.2f g (report assumed a 1 g limit)\n', ay97/g);

% results table
Tb = [table(labels, 'VariableNames', {'surface_compound'}), array2table([mu ay/g], ...
    'VariableNames', [{'mu'} arrayfun(@(v) sprintf('ay_g_%dkmh', v), kmh, 'UniformOutput', false)])];
writetable(Tb, fullfile(root,'results','data','02_friction_limit_ay.csv'));
writetable(array2table(vmax, 'VariableNames', {'vmax_R50_kmh','vmax_R100_kmh','vmax_R150_kmh'}), ...
    fullfile(root,'results','data','02_max_speed_by_radius.csv'));

% Figure 1: minimum radius vs speed
cols = lines(nC);
fig = figure('Position',[100 100 900 540],'Color','w'); hold on;
ls = {'-','--'};
for c = 1:nC
    plot(kmh, Rmin(c,:), ls{strcmp(cases{c,2},'winter')+1}, 'Color', cols(c,:), 'LineWidth', 1.8);
end
yline(100,'k:','100 m bend'); grid on; set(gca,'YScale','log');
xlabel('speed (km/h)'); ylabel('minimum steady turn radius (m)');
legend(labels, 'Location','northwest', 'Interpreter','none');
title('Minimum radius vs speed: road condition and tire compound (solid = summer, dashed = winter)');
exportgraphics(fig, fullfile(root,'results','figures','02_min_radius_vs_speed.png'),'Resolution',150); close(fig);

% Figure 2: lateral-acceleration limit vs friction, with the point-mass line mu*g
muv = linspace(0.05, 1.0, 40); ayv = nan(size(muv));
for k = 1:numel(muv)
    ayv(k) = cornering_limit(p, make_scenario(p,'tire','mf','mu',muv(k)), 60/3.6, 0.2);
end
fig = figure('Position',[100 100 900 480],'Color','w');
plot(muv, ayv/g, 'r-','LineWidth',2); hold on;
plot(muv, muv, 'k--','LineWidth',1.5);
grid on; xlabel('peak friction \mu'); ylabel('steady ay limit at 60 km/h (g)');
legend('bicycle + Magic Formula limit (60 km/h)','point-mass limit \mu g','Location','northwest');
title('The friction limit is set by mu, but the car reaches it below mu*g');
exportgraphics(fig, fullfile(root,'results','figures','02_ay_limit_vs_mu.png'),'Resolution',150); close(fig);
writetable(table(muv.', ayv.'/g, muv.', 'VariableNames', {'mu','ay_limit_60kmh_g','point_mass_mu'}), ...
    fullfile(root,'results','data','02_ay_limit_vs_mu.csv'));
fprintf('\nWrote results/data/02_*.csv and results/figures/02_*.png\n');

%% ---- local helper ----
function s = fmt(v)
if isfinite(v), s = sprintf('%d', v); else, s = '-'; end
end
