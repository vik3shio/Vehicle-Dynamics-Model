%% run_03_geography_routes.m
% Insight: driving conditions by geography and season. Three synthetic but realistic
% routes (Nordic rural winter, Mediterranean mountain dry, Atlantic coastal wet), each
% with a friction-limited speed profile computed from the nonlinear bicycle limit
% (run_02 method). Summer vs winter tires are compared on each route.
% Route geometry is random but seeded, so it is reproducible.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); g = p.g;

% ---- lateral-acceleration limit table ay_max(mu, u) from the nonlinear model ----
mus = [0.07 0.18 0.20 0.30 0.55 0.80 0.85];
uG  = (10:5:130)/3.6;
ayT = nan(numel(mus), numel(uG));
for i = 1:numel(mus)
    sc = make_scenario(p,'tire','mf','mu',mus(i));
    for j = 1:numel(uG)
        ayT(i,j) = cornering_limit(p, sc, uG(j), 0.2);
    end
end
writetable(array2table([mus.' ayT/g], 'VariableNames', [{'mu'} arrayfun(@(v) sprintf('ay_g_%dkmh', round(v*3.6)), uG, 'UniformOutput', false)]), ...
    fullfile(root,'results','data','03_ay_limit_table.csv'));

% ---- routes ----
routes = struct('name',{'Nordic rural, winter','Nordic rural, spring','Mediterranean mountain, dry','Atlantic coast, wet'}, ...
    'seed',{11, 11, 23, 37}, 'R',{[80 120 200 400],[80 120 200 400],[20 25 35 60],[150 300 600 1000]}, ...
    'Lrange',{[50 400],[50 400],[30 150],[100 500]}, 'cruise_kmh',{80,80,70,100}, ...
    'surf',{'winter','spring','dry','wet'});
summary = {};
fig1 = figure('Position',[100 100 1000 620],'Color','w');
fig_i = 0;
for r = 1:numel(routes)
    R = routes(r);
    [s, kap, surf] = make_route(R, 6000);
    for compound = {'summer','winter'}
        comp = compound{1};
        mu_s = zeros(size(s));
        for i = 1:numel(s), mu_s(i) = road_condition(surf{i}, comp); end
        [v, t] = speed_profile(s, kap, mu_s, R.cruise_kmh/3.6, uG, ayT, mus, g);
        limited = mean(v < R.cruise_kmh/3.6 - 1e-6);
        summary(end+1,:) = {R.name, comp, t, 3.6*mean(v), 3.6*min(v), 100*limited, ...
            100*mean(strcmp(surf,'ice') | strcmp(surf,'snow'))}; %#ok<AGROW>
    end
end

% Summary table
Tsum = cell2table(summary, 'VariableNames', {'route','tires','time_s','avg_speed_kmh','min_speed_kmh','pct_distance_limited','pct_distance_snow_ice'});
writetable(Tsum, fullfile(root,'results','data','03_route_summary.csv'));
disp(Tsum);
for r = 1:numel(routes)
    ts = Tsum.time_s(strcmp(Tsum.route, routes(r).name));
    fprintf('%-30s winter-tire time saving: %+5.1f %%\n', routes(r).name, 100*(ts(1)-ts(2))/ts(1));
end

% Figure: speed profiles for the Nordic winter route, summer vs winter tires
[s, kap, surf] = make_route(routes(1), 6000);
mu_sum = arrayfun(@(i) road_condition(surf{i},'summer'), 1:numel(s)).';
mu_win = arrayfun(@(i) road_condition(surf{i},'winter'), 1:numel(s)).';
[vS] = speed_profile(s, kap, mu_sum, routes(1).cruise_kmh/3.6, uG, ayT, mus, g);
[vW] = speed_profile(s, kap, mu_win, routes(1).cruise_kmh/3.6, uG, ayT, mus, g);
fig = figure('Position',[100 100 1000 480],'Color','w');
plot(s/1000, 3.6*vS, 'b-', 'LineWidth', 1.2); hold on;
plot(s/1000, 3.6*vW, 'r-', 'LineWidth', 1.2);
yyaxis right; plot(s/1000, kap*1000, 'k:', 'LineWidth', 0.8); ylabel('curvature (1/km)');
yyaxis left; grid on; xlabel('distance (km)'); ylabel('speed (km/h)');
legend('summer tires','winter tires','curvature','Location','southwest');
title('Nordic rural road (winter): friction-limited speed profile');
exportgraphics(fig, fullfile(root,'results','figures','03_nordic_speed_profile.png'),'Resolution',150); close(fig);
writetable(table(s, kap, surf, 3.6*vS, 3.6*vW, 'VariableNames', {'s_m','curvature_1pm','surface','v_summer_kmh','v_winter_kmh'}), ...
    fullfile(root,'results','data','03_nordic_profile.csv'));
fprintf('\nWrote results/data/03_*.csv and results/figures/03_*.png\n');

%% ---- local helpers ----
function [s, kap, surf] = make_route(R, Ltot)
rng(R.seed);
s = []; kap = []; surf = {};
pos = 0;
while pos < Ltot
    Lseg = R.Lrange(1) + (R.Lrange(2)-R.Lrange(1))*rand;
    % straight, then a curve with radius drawn from R.R
    kStr = 0; Rc = R.R(randi(numel(R.R)));
    isCurve = rand < 0.6;
    if isCurve, kC = (1/Rc)*(2*(rand<0.5)-1); else, kC = 0; end
    ds = 1; n = round(Lseg);
    sk = (0:n-1)*ds + pos;
    s = [s, sk]; kap = [kap, kC*ones(1,n)]; %#ok<AGROW>
    surf = [surf, repmat({surface_for(R.surf)}, 1, n)]; %#ok<AGROW>
    pos = pos + n*ds;
end
s = s(:); kap = kap(:); surf = surf(:);
end

function name = surface_for(kind)
switch kind
    case 'winter', u = rand; if u < 0.35, name = 'dry'; elseif u < 0.80, name = 'snow'; else, name = 'ice'; end
    case 'spring', if rand < 0.8, name = 'dry'; else, name = 'wet'; end
    case 'dry',    name = 'dry';
    case 'wet',    if rand < 0.7, name = 'wet'; else, name = 'dry'; end
end
end

function [v, t] = speed_profile(s, kap, mu_s, vcruise, uG, ayT, mus, g)
%SPEED_PROFILE  Friction-limited speed profile with braking and traction limits.
N = numel(s); ds = s(2)-s(1);
v = vcruise*ones(N,1);
for i = 1:N
    if abs(kap(i)) > 1e-6
        row = ayT(abs(mus-mu_s(i))<1e-9, :);
        if isempty(row), error('no ay table row for mu = %g', mu_s(i)); end
        ok = row(:) >= (uG(:).^2)*abs(kap(i));
        if any(ok), vl = max(uG(ok)); else, vl = 0.5*uG(1); end
        v(i) = min(v(i), vl);
    end
end
for i = N-1:-1:1                                   % braking limit 0.8 mu g
    v(i) = min(v(i), sqrt(v(i+1)^2 + 2*0.8*mu_s(i)*g*ds));
end
for i = 2:N                                        % traction limit 0.3 mu g
    v(i) = min(v(i), sqrt(v(i-1)^2 + 2*0.3*mu_s(i)*g*ds));
end
t = sum(ds ./ max(v,0.5));
end
