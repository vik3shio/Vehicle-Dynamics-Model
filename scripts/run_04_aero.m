%% run_04_aero.m
% Insight: aerodynamics (report: "further refinement ... aerodynamics"). Two effects are
% added to the bicycle with the state u now integrated:
%  (A) drag and rolling resistance -> coast-down and energy per km (longitudinal dynamics)
%  (B) crosswind gust -> side force and yaw moment (centre of pressure behind the CG)
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); g = p.g;
q100 = 0.5*p.rho*(100/3.6)^2;

%% A. Drag and rolling resistance
sc = make_scenario(p,'tire','mf','fixed_u',false,'aero',true,'delta',@(t) 0);
x0 = [120/3.6; 0;0;0;0;0;0;0];
[t, X] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc), x0, 0, 120, 0.01, 'rk4');
uk = X(:,1)*3.6;
i60 = find(uk <= 60, 1);
Fd100 = q100*p.Cd*p.Af; Frr = p.Crr*p.m*g;
Ptot100 = (Fd100 + Frr)*100/3.6/1000;               % kW at 100 km/h
Ekwh100 = (Fd100 + Frr)*1e5/3.6e6;                  % kWh per 100 km (tractive, no drivetrain losses)
fprintf('A. Coast-down from 120 km/h: reaches 60 km/h after %.1f s, distance %.0f m\n', t(i60), X(i60,5));
fprintf('   at 100 km/h: drag %.0f N, rolling %.0f N, road-load power %.1f kW, tractive energy %.1f kWh/100 km\n', ...
    Fd100, Frr, Ptot100, Ekwh100);
fprintf('   drag share of road load at 100 km/h: %.0f %%\n', 100*Fd100/(Fd100+Frr));

% sensitivity of energy per 100 km at 100 km/h
Cd_list = [0.25 0.30 0.35]; Af_list = [2.0 2.2 2.4];
E = zeros(numel(Cd_list), numel(Af_list));
for i = 1:numel(Cd_list), for j = 1:numel(Af_list)
    E(i,j) = (q100*Cd_list(i)*Af_list(j) + Frr)*1e5/3.6e6;
end, end
fprintf('   tractive energy (kWh/100 km) at 100 km/h:  Af = %s m^2\n', num2str(Af_list));
for i = 1:numel(Cd_list), fprintf('     Cd = %.2f : %s\n', Cd_list(i), num2str(E(i,:), '%8.2f')); end
writetable(array2table([Cd_list.' E], 'VariableNames', [{'Cd'} arrayfun(@(a) sprintf('kWh100_Af%.1f',a), Af_list, 'UniformOutput', false)]), ...
    fullfile(root,'results','data','04_energy_sensitivity.csv'));

fig = figure('Position',[100 100 900 480],'Color','w');
plot(t, uk, 'b-', 'LineWidth', 2); hold on;
yline(60,'k:'); grid on; xlabel('t (s)'); ylabel('speed (km/h)');
title(sprintf('Coast-down with aero drag: 120 to 60 km/h in %.1f s', t(i60)));
exportgraphics(fig, fullfile(root,'results','figures','04_coastdown.png'),'Resolution',150); close(fig);

%% B. Crosswind gust response (straight line at 100 km/h, speed held)
wind_peak = [6 9 12];                        % m/s crosswind gust peaks
gust = @(wpk) @(t) wpk*((t>=2) & (t<=3.5)).*0.5.*(1-cos(2*pi*(t-2)/1.5));
tt = 0:0.005:10;
fig = figure('Position',[100 100 1000 480],'Color','w');
subplot(1,2,1); hold on;
subplot(1,2,2); hold on;
rows = [];
for wpk = wind_peak
    sc = make_scenario(p,'tire','mf','fixed_u',true,'aero',true,'wind',gust(wpk),'delta',@(t) 0);
    x0 = [100/3.6;0;0;0;0;0;0;0];
    [t, X] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc), x0, 0, 10, 0.005, 'rk4');
    subplot(1,2,1); plot(t, X(:,6), 'LineWidth', 1.6, 'DisplayName', sprintf('%d m/s gust', wpk));
    subplot(1,2,2); plot(t, rad2deg(X(:,4)), 'LineWidth', 1.6, 'DisplayName', sprintf('%d m/s gust', wpk));
    rows = [rows; wpk, X(end,6), max(abs(rad2deg(X(:,4)))), max(abs(X(:,3)))]; %#ok<AGROW>
end
subplot(1,2,1); grid on; xlabel('t (s)'); ylabel('lateral displacement Y (m)'); legend('Location','northwest'); title('Drift after the gust (no driver correction)');
subplot(1,2,2); grid on; xlabel('t (s)'); ylabel('heading \psi (deg)'); legend('Location','northwest'); title('Yaw response');
exportgraphics(fig, fullfile(root,'results','figures','04_crosswind_gust.png'),'Resolution',150); close(fig);
fprintf('\nB. Crosswind gust at 100 km/h (Cyb = %.1f, d_cp = %.2f m)\n', p.Cyb, p.dcp);
fprintf('   gust peak (m/s) | lateral displacement at 10 s (m) | max |heading| (deg) | max |r| (rad/s)\n');
for k = 1:size(rows,1), fprintf('   %14.0f | %28.2f | %19.2f | %16.3f\n', rows(k,1), rows(k,2), rows(k,3), rows(k,4)); end

% state order [u v r psi X Y phi phid]: X is forward (psi = 0), Y is lateral
% sensitivity to aerodynamic side-force slope and centre-of-pressure offset (9 m/s gust)
Cyb_list = [0.4 0.8 1.2]; dcp_list = [0 0.25 0.5];
Ysens = zeros(numel(Cyb_list), numel(dcp_list));
for i = 1:numel(Cyb_list), for j = 1:numel(dcp_list)
    pp = p; pp.Cyb = Cyb_list(i); pp.dcp = dcp_list(j);
    sc = make_scenario(pp,'tire','mf','fixed_u',true,'aero',true,'wind',gust(9),'delta',@(t) 0);
    [~, X] = simulate_fixed(@(t,x) bicycle_nl(t,x,pp,sc), [100/3.6;0;0;0;0;0;0;0], 0, 10, 0.005, 'rk4');
    Ysens(i,j) = X(end,6);
end, end
fprintf('\n   sensitivity, 9 m/s gust: lateral displacement at 10 s (m)\n');
fprintf('   Cyb \\ d_cp (m) |'); fprintf(' %8.2f', dcp_list); fprintf('\n');
for i = 1:numel(Cyb_list), fprintf('   %13.1f |', Cyb_list(i)); fprintf(' %8.2f', Ysens(i,:)); fprintf('\n'); end
writetable(array2table([Cyb_list.' Ysens], 'VariableNames', [{'Cyb'} arrayfun(@(d) sprintf('Y10_dcp%.2f',d), dcp_list, 'UniformOutput', false)]), ...
    fullfile(root,'results','data','04_crosswind_sensitivity.csv'));
writetable(array2table(rows, 'VariableNames', {'gust_peak_mps','Y10_m','max_heading_deg','max_r_radps'}), ...
    fullfile(root,'results','data','04_crosswind_gusts.csv'));
fprintf('\nWrote results/data/04_*.csv and results/figures/04_*.png\n');
