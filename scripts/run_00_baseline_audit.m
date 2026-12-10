%% run_00_baseline_audit.m
% Reproduces the report's baseline (2-DOF linear bicycle, 75 km/h), verifies the
% integrators, and audits the original MATLAB code (reference/original_github_code).
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params();
u = p.u0; d = p.del0; g = p.g;
[A, Bd] = bicycle_linear(p, u);
f  = @(t,x) A*x + Bd*d;
T  = 5;
dts = [0.1 0.05 0.02 0.01 0.005 0.001];
xs = @(tt) (expm(A*tt)-eye(2))*(A\(Bd*d));          % exact [v; r] at time tt from rest

%% A. Integrator accuracy on the report model
fprintf('\n=== A. Integrator accuracy (report model, u = %.2f m/s, step %.2f rad, T = %g s) ===\n', u, d, T);
fprintf('eig(A) = [%s]\n', num2str(eig(A).', 6));
xT = xs(T);
errE = zeros(size(dts)); errR = errE; errW = errE;
for k = 1:numel(dts)
    [~,Xe] = simulate_fixed(f,[0;0],0,T,dts(k),'euler');
    [~,Xr] = simulate_fixed(f,[0;0],0,T,dts(k),'rk4');
    Xw     = rk4_as_written(f,[0;0],T,dts(k));
    errE(k) = norm(Xe(end,:).' - xT);
    errR(k) = norm(Xr(end,:).' - xT);
    errW(k) = norm(Xw(end,:).' - xT);
    fprintf('dt=%-7g Euler %.3e | RK4 textbook %.3e | RK4 as written (report code) %.3e\n', dts(k), errE(k), errR(k), errW(k));
end
oE = polyfit(log(dts(1:5)),log(errE(1:5)),1);
oR = polyfit(log(dts(1:5)),log(errR(1:5)),1);
oW = polyfit(log(dts(1:5)),log(errW(1:5)),1);
fprintf('observed order (dt = 0.1 ... 0.005): Euler %.2f | RK4 textbook %.2f | RK4 as written %.2f\n', oE(1), oR(1), oW(1));
writetable(table(dts.', errE.', errR.', errW.', ...
    'VariableNames', {'dt','err_euler','err_rk4_textbook','err_rk4_as_written'}), ...
    fullfile(root,'results','data','00_integrator_errors.csv'));

%% B. What does the as-written RK4 integrate?
fprintf('\n=== B. What does the as-written RK4 actually integrate? ===\n');
Xw = rk4_as_written(f,[0;0],T,1e-3);
xS = (expm(A*T*(4/3))-eye(2))*(A\(Bd*d));          % exact solution of x' = (4/3)(A x + Bd*delta)
fprintf('weights in the report code sum to %.4f (must be 1)\n', 1/6+1/3+1/3+1/2);
fprintf('|as-written RK4(T) - exact solution of x'' = (4/3) f| = %.2e\n', norm(Xw(end,:).' - xS));
fprintf('|as-written RK4(T) - exact solution of x'' = f|       = %.2e\n', norm(Xw(end,:).' - xT));

%% C. Stability speed
fprintf('\n=== C. Stability speed (report: 228 km/h) ===\n');
uc = critical_speed(p);
fprintf('closed form  u_c = L*sqrt(Cf*Cr/(m(aCf-bCr))) = %.3f m/s = %.1f km/h\n', uc, uc*3.6);
us = linspace(5, 90, 500); mx = zeros(size(us));
for k = 1:numel(us), [Ak,~] = bicycle_linear(p, us(k)); mx(k) = max(real(eig(Ak))); end
idx = find(mx(1:end-1) < 0 & mx(2:end) >= 0, 1);
ucn = interp1(mx(idx:idx+1), us(idx:idx+1), 0);
fprintf('numerical eigenvalue crossing         = %.3f m/s = %.1f km/h\n', ucn, ucn*3.6);

%% D. Speed-sweep matrix constant
fprintf('\n=== D. Report speed sweep (eulerperformace.m hard-codes A(2,1) = -0.0113) ===\n');
for vk = [20 50 75 100]
    [Ak,~] = bicycle_linear(p, vk/3.6); Ah = Ak; Ah(2,1) = -0.0113;
    fprintf('%4d km/h: A21 correct %8.5f | max Re(eig) correct %+8.4f | with hard-coded A21 %+8.4f\n', ...
        vk, Ak(2,1), max(real(eig(Ak))), max(real(eig(Ah))));
end

%% E. Steady-state cornering at 75 km/h: linear tires vs Magic Formula tires
fprintf('\n=== E. Steady-state cornering at 75 km/h: linear tires vs Magic Formula ===\n');
dl  = linspace(0.002, 0.1, 80);
scM = make_scenario(p,'tire','mf','mu',p.mu0);
ay_lin = zeros(size(dl)); ay_mf = nan(size(dl)); corn = false(size(dl)); beta_mf = nan(size(dl));
for k = 1:numel(dl)
    xl = -A\(Bd*dl(k)); ay_lin(k) = u*xl(2);
end
x_prev = [];
for k = 1:numel(dl)                      % continuation along the normal-cornering branch
    s = steady_cornering(p, scM, u, dl(k), x_prev);
    beta_mf(k) = s.beta;
    corn(k) = s.converged && abs(s.beta) < deg2rad(15);
    if corn(k), ay_mf(k) = s.ay; x_prev = s.x; end
end
kmax = find(corn, 1, 'last');
kl = find(abs(ay_mf - ay_lin)./ay_lin > 0.10, 1);
xl = -A\(Bd*d);
fprintf('linear model at delta = 0.1 rad : v = %6.2f m/s, r = %5.3f rad/s, ay = %4.2f g, beta = %5.1f deg\n', ...
    xl(1), xl(2), u*xl(2)/g, rad2deg(atan2(xl(1),u)));
sL = steady_cornering(p, scM, u, d, []);
if sL.converged
    fprintf('MF tires at delta = 0.1 rad    : equilibrium with beta = %.1f deg, ay = %.2f g (a drift state, not cornering)\n', rad2deg(sL.beta), sL.ay/g);
else
    fprintf('MF tires at delta = 0.1 rad    : no equilibrium\n');
end
fprintf('MF normal-cornering branch (|beta| < 15 deg): largest steer angle %.4f rad, max ay = %.2f g (mu*g = %.2f g)\n', ...
    dl(kmax), max(ay_mf)/g, p.mu0);
fprintf('linear model departs from MF by more than 10%% at delta = %.4f rad (linear ay = %.2f g)\n', dl(kl), ay_lin(kl)/g);
fprintf('kinematic check: ay = u^2*delta/L at delta = 0.1 rad = %.2f g\n', u^2*0.1/p.L/g);
[A96,B96] = bicycle_linear(p, 96/3.6);
x96 = -A96\(B96*d);
fprintf('report claim "96 km/h at 0.1 rad is just under 1 g" -> linear model gives %.2f g\n', (96/3.6)*x96(2)/g);

fig = figure('Position',[100 100 900 540],'Color','w');
plot(dl, ay_lin/g, 'b--','LineWidth',2); hold on;
plot(dl, u^2*dl/p.L/g, 'k:','LineWidth',1.5);
plot(dl(corn), ay_mf(corn)/g, 'r-','LineWidth',2);
yline(p.mu0,'m-.','LineWidth',1.2);
grid on; xlabel('steer angle \delta (rad)'); ylabel('steady lateral acceleration (g)');
legend('linear tires (report model)','kinematic u^2\delta/L','Magic Formula, normal cornering (|\beta| < 15^\circ)','friction limit \mu','Location','northwest');
title('75 km/h: the linear tire model exceeds the friction limit');
exportgraphics(fig, fullfile(root,'results','figures','00_steady_ay_vs_steer.png'),'Resolution',150); close(fig);
writetable(table(dl.', ay_lin.'/g, ay_mf.'/g, (u^2*dl/p.L).'/g, beta_mf.'*180/pi, ...
    'VariableNames', {'delta_rad','ay_linear_g','ay_mf_g','ay_kinematic_g','beta_mf_deg'}), ...
    fullfile(root,'results','data','00_steady_ay_vs_steer.csv'));

%% Figure: integrators
[tE,Xe] = simulate_fixed(f,[0;0],0,T,0.01,'euler');
[tR,Xr] = simulate_fixed(f,[0;0],0,T,0.01,'rk4');
Xw = rk4_as_written(f,[0;0],T,0.01);
tw = linspace(0,T,size(Xw,1)).';
exact = zeros(numel(tE),1); scaled = zeros(numel(tE),1);
for k = 1:numel(tE)
    xk = xs(tE(k)); exact(k) = xk(1);
    xsk = (expm(A*(4/3)*tE(k))-eye(2))*(A\(Bd*d)); scaled(k) = xsk(1);
end
fig = figure('Position',[100 100 900 520],'Color','w');
plot(tE, exact, 'k-','LineWidth',2); hold on;
plot(tE, scaled, 'm--','LineWidth',1.2);
plot(tE, Xe(:,1),'b-.','LineWidth',1.2);
plot(tR, Xr(:,1),'g:','LineWidth',2);
plot(tw, Xw(:,1),'r-','LineWidth',1.2);
grid on; xlabel('t (s)'); ylabel('lateral speed v (m/s)');
legend('exact (report model)','exact, time scaled by 4/3','Euler dt = 0.01','RK4 textbook dt = 0.01','RK4 as written (report code)','Location','southeast');
title('The as-written RK4 solves x'' = (4/3) f(x)');
exportgraphics(fig, fullfile(root,'results','figures','00_integrator_audit.png'),'Resolution',150); close(fig);

fprintf('\nWrote results/figures/00_*.png and results/data/00_*.csv\n');

%% ---- local helpers ----
function X = rk4_as_written(f, x0, T, dt)
%RK4_AS_WRITTEN  Exact replica of the report's test2_RK4.m stepping (weight 1/2 on stage 4).
%   Returns X with one row per time step (N+1 rows).
N = round(T/dt); x = x0(:); X = zeros(N+1, numel(x));
X(1,:) = x.';
for n = 1:N
    t0 = (n-1)*dt;
    k1 = f(t0, x);
    k2 = f(t0+dt/2, x + 0.5*dt*k1);
    k3 = f(t0+dt/2, x + 0.5*dt*k2);
    k4 = f(t0+dt,   x + dt*k3);
    x  = x + dt*((1/6)*k1 + (1/3)*k2 + (1/3)*k3 + (1/2)*k4);
    X(n+1,:) = x.';
end
end
