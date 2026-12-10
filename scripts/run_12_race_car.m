%% run_12_race_car.m
% Insight: the same model re-parameterised for a motorsport car (master's: vehicle dynamics design).
% Race-car parameters are ASSUMPTIONS, not measured values: m = 1000 kg, a = 1.25 m, b = 1.35 m,
% Iz = 1500 kg m^2, Cf = 60000 N/rad, Cr = 66000 N/rad (per axle, at the reference loads), dry
% friction mu = 1.3 (slick tires on asphalt). The road car from vehicle_params is the comparison.
% Questions: (1) what balance (understeer gradient) does the race car have, and where is its
% critical speed? (2) how does the front/rear stiffness split trade against the friction-limited
% lateral acceleration? (3) how much steer does a given lateral acceleration need (linear theory)?
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
road = vehicle_params(); g = road.g;
race = road;
race.m = 1000; race.a = 1.25; race.b = 1.35; race.Iz = 1500;
race.Cf = 60000; race.Cr = 66000; race.mu0 = 1.3;
race.Fzf0 = race.m*g*race.b/(race.a+race.b); race.Fzr0 = race.m*g*race.a/(race.a+race.b);
race.Fzf_ref = race.Fzf0; race.Fzr_ref = race.Fzr0;
L = race.a + race.b;
Kgrad = @(q) q.m*(q.b*q.Cr - q.a*q.Cf)/(L*q.Cf*q.Cr);     % rad per (m/s^2); > 0 understeer
ctot = race.Cf + race.Cr;
mu_race = 1.3; u150 = 150/3.6; u80 = 80/3.6;

% ---- road car vs race car ----
rr = {'road car', road; 'race car', race};
fprintf('%-10s %8s %8s %8s %8s %12s %12s %12s\n', 'car', 'm kg', 'Cf', 'Cr', 'front %', 'K deg/g', 'u_c km/h', 'ay_max g');
SUM = zeros(2,6);
for i = 1:2
    q = rr{i,2};
    Kdg = Kgrad(q)*g*180/pi;
    if q.a*q.Cf - q.b*q.Cr > 0, uc = critical_speed(q)*3.6; else, uc = Inf; end
    mu_i = q.mu0; ay = cornering_limit(q, make_scenario(q,'tire','mf','mu',mu_i), 100/3.6, 0.2)/g;
    fprintf('%-10s %8.0f %8.0f %8.0f %8.1f %12.2f %12.1f %12.2f\n', rr{i,1}, q.m, q.Cf, q.Cr, 100*q.Cf/(q.Cf+q.Cr), Kdg, uc, ay);
    SUM(i,:) = [q.m, q.Cf, q.Cr, Kdg, uc, ay];
end
writetable(array2table(SUM, 'VariableNames', {'m_kg','Cf','Cr','understeer_deg_per_g','u_c_kmh','ay_max_g'}, ...
    'RowNames', {'road','race'}), fullfile(root,'results','data','12_car_summary.csv'), 'WriteRowNames', true);

% ---- balance sweep (total stiffness fixed, front share varied) ----
shares = (0.40:0.025:0.55).';
S = zeros(numel(shares), 4);
for i = 1:numel(shares)
    q = race; q.Cf = shares(i)*ctot; q.Cr = (1-shares(i))*ctot;
    S(i,1) = Kgrad(q)*g*180/pi;                                 % deg per g (positive = understeer)
    if q.a*q.Cf - q.b*q.Cr > 0, S(i,2) = critical_speed(q)*3.6; else, S(i,2) = Inf; end
    S(i,3) = cornering_limit(q, make_scenario(q,'tire','mf','mu',mu_race), u150, 0.2)/g;
    S(i,4) = cornering_limit(q, make_scenario(q,'tire','mf','mu',mu_race), u80, 0.2)/g;
end
writetable(array2table([shares, S], 'VariableNames', {'front_share','understeer_deg_per_g', ...
    'u_c_kmh','ay_max_150kmh_g','ay_max_80kmh_g'}), fullfile(root,'results','data','12_race_balance_sweep.csv'));
fprintf('\nbalance sweep (race car, mu = 1.3, total cornering stiffness fixed)\n');
fprintf('%-12s %12s %12s %16s\n', 'front share', 'K deg/g', 'u_c km/h', 'ay max 150 km/h');
for i = 1:numel(shares)
    ucs = 'understeer'; if isfinite(S(i,2)), ucs = sprintf('%.1f', S(i,2)); end
    fprintf('%-12.3f %12.2f %12s %16.2f\n', shares(i), S(i,1), ucs, S(i,3));
end

% ---- steering needed for a given lateral acceleration (linear theory, race car at 150 km/h) ----
ayg = (0.2:0.1:1.4).';
dl = L*ayg*g/u150^2 + Kgrad(race)*ayg*g;                       % rad: Ackermann term + understeer term
writetable(table(ayg, rad2deg(dl), 'VariableNames', {'ay_g','steer_deg_150kmh'}), ...
    fullfile(root,'results','data','12_race_steer_vs_ay.csv'));
fprintf('\nsteer needed at 150 km/h (linear theory): %.2f deg at 1.0 g, %.2f deg at 1.3 g\n', ...
    rad2deg(interp1(ayg, dl, 1.0)), rad2deg(interp1(ayg, dl, 1.3)));

% ---- figure ----
fig = figure('Position',[100 100 1150 430],'Color','w');
subplot(1,3,1); hold on;
plot(shares*100, S(:,1), 'o-', 'LineWidth', 1.5, 'Color',[0.2 0.4 0.8]);
yline(0,'k-'); grid on; xlabel('front share of cornering stiffness (%)'); ylabel('understeer gradient (deg/g)');
title('Balance');
subplot(1,3,2); hold on;
plot(shares*100, S(:,3), 'o-', 'LineWidth', 1.5, 'Color',[0.2 0.6 0.3]);
plot(shares*100, S(:,4), 's--', 'LineWidth', 1.2, 'Color',[0.2 0.6 0.3]);
grid on; xlabel('front share (%)'); ylabel('friction-limited ay (g)'); title('Limit at mu = 1.3');
legend({'150 km/h','80 km/h'}, 'Location','best');
subplot(1,3,3); hold on;
plot(ayg, rad2deg(dl), 'k-', 'LineWidth', 1.5);
grid on; xlabel('lateral acceleration (g)'); ylabel('steer angle (deg)');
title('Steer vs ay at 150 km/h (linear)');
exportgraphics(fig, fullfile(root,'results','figures','12_race_car.png'),'Resolution',150);
close(fig);
fprintf('\nWrote results/data/12_*.csv and results/figures/12_race_car.png\n');
