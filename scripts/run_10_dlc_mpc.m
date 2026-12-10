%% run_10_dlc_mpc.m
% Insight: planning and control under friction limits (master's: control, navigation and planning).
% Path: an approximate double lane change, 3.5 m shift with tanh transitions at X = 30 m and
% 80 m. A stylized approximation of the ISO 3888-2 maneuver, not the standard itself.
% Speed is fixed; the controllers steer only.
%   (1) pure pursuit: geometric, no tire or friction model;
%   (2) nominal MPC: linear bicycle and friction limit at mu = 0.85 (assumed);
%   (3) friction-aware MPC on the nominal path: stiffness and friction limit from the true mu
%       (oracle; in practice mu comes from the estimator in run_08);
%   (4) friction-aware planner: stretches the lane change so that the peak lateral acceleration of
%       the path fits the friction limit, then tracks it with the friction-aware MPC.
% Constraints in the MPC, both as quadratic hinges: |ay| <= kappa*mu*g (kappa = 0.9) and a
% sideslip bound |v| <= u*tan(8 deg) (stability; applied to all MPC variants). Steering is limited
% by the physical limit (0.2 rad). The kinematic steer at the friction limit, delta_kin = a_max*L/u^2,
% is reported but not used as a hard bound: near the limit the tires are nonlinear, and a hard
% bound at delta_kin made the nominal MPC saturate on dry 80 km/h.
% MPC solver: own box-constrained QP solved with accelerated projected gradient (FISTA), since
% quadprog is not available here. Truth: nonlinear Magic Formula bicycle with the true friction.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); g = p.g; L = p.a + p.b;
cfg.W = 3.5; cfg.X1 = 30; cfg.X2 = 80; cfg.k = 0.1;        % nominal path
cfg.Tc = 0.05; cfg.N = 30; cfg.kappa = 0.9; cfg.dlim = 0.2; % control period, horizon, margin, steer limit
cfg.bmax = 8;                                                % sideslip limit (deg)
cfg.dt_sim = 0.005; cfg.Tend = 9;
cfg.qY = 1; cfg.qpsi = 20; cfg.R = 20; cfg.rho = 5; cfg.rhob = 50; cfg.iters = 400;
cfg.p = p; cfg.g = g; cfg.L = L;

scen = {'dry, 60 km/h', 0.85, 60; 'dry, 80 km/h', 0.85, 80; 'ice, 60 km/h', 0.20, 60; 'ice, 80 km/h', 0.20, 80};
ctrls = {'pure pursuit', 'nominal MPC (mu=0.85)', 'friction-aware MPC', 'friction-aware planner'};
rows = {}; LOG = {};
for si = 1:size(scen,1)
    mu = scen{si,2}; u = scen{si,3}/3.6;
    ay_env = min(cfg.kappa*mu*g, (mu/0.85)*(p.Cf + p.Cr)*deg2rad(cfg.bmax)/p.m);  % friction and slip envelope (linear model)
    ks = min(cfg.k, sqrt(ay_env/(0.385*cfg.W*u^2)));                             % steepness that fits the envelope
    X1s = cfg.X1; X2s = cfg.X2;
    if ks < cfg.k, X1s = max(cfg.X1, 3/ks); X2s = X1s + 4/ks; end     % stretch; start on the centreline (tanh(-3) ~ -1)
    for ci = 1:4
        cfg_i = cfg;
        if ci == 4, cfg_i.k = ks; cfg_i.X1 = X1s; cfg_i.X2 = X2s; end
        out = run_dlc(u, mu, ci, cfg_i);
        eY = out.Y - dlc_ref(out.X, cfg_i);
        ayg = out.ay/g;
        beta_deg = rad2deg(out.beta);
        shift = max(out.Y);
        if max(abs(beta_deg)) > 30
            status = 'unstable';
        elseif max(abs(eY)) < 1.0 && shift > 3.0 && max(abs(beta_deg)) < 15
            status = 'completed';
        else
            status = 'deviates';
        end
        rows(end+1,:) = {scen{si,1}, ctrls{ci}, cfg_i.k, shift, max(abs(eY)), sqrt(mean(eY.^2)), ...
            max(abs(ayg)), max(abs(out.ay))/(mu*g), max(abs(beta_deg)), rad2deg(out.dkin), status}; %#ok<AGROW>
        LOG{end+1} = struct('scen', scen{si,1}, 'ctrl', ctrls{ci}, 'out', out, 'eY', eY); %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'scenario','controller','path_k_per_m','shift_achieved_m', ...
    'max_abs_eY_m','rms_eY_m','peak_ay_g','friction_use','max_beta_deg','delta_kin_deg','status'});
fprintf('\n%-14s %-24s %6s %7s %8s %7s %8s %8s %8s %8s  %s\n', 'scenario','controller','k 1/m', ...
    'shift m','max|eY|','rms eY','peak ay','ay/mu g','max beta','dkin deg','status');
for i = 1:height(T)
    fprintf('%-14s %-24s %6.3f %7.2f %8.2f %7.2f %8.2f %8.2f %8.1f %8.2f  %s\n', T.scenario{i}, T.controller{i}, ...
        T.path_k_per_m(i), T.shift_achieved_m(i), T.max_abs_eY_m(i), T.rms_eY_m(i), T.peak_ay_g(i), ...
        T.friction_use(i), T.max_beta_deg(i), T.delta_kin_deg(i), T.status{i});
end
writetable(T, fullfile(root,'results','data','10_dlc_mpc_metrics.csv'));

Trows = [];
for q = 1:numel(LOG)
    o = LOG{q}.out; n = numel(o.t);
    Trows = [Trows; [repmat(q,n,1), o.t, o.X, o.Y, LOG{q}.eY, rad2deg(o.delta), o.ay/g, rad2deg(o.beta)]]; %#ok<AGROW>
end
writetable(array2table(Trows, 'VariableNames', {'run','t_s','X_m','Y_m','eY_m','delta_deg','ay_g','beta_deg'}), ...
    fullfile(root,'results','data','10_dlc_mpc_histories.csv'));

% ---- figure ----
fig = figure('Position',[100 100 1150 720],'Color','w');
cols = [0.2 0.2 0.2; 0.85 0.33 0.1; 0.1 0.45 0.9; 0.15 0.6 0.2];
names = cellfun(@(c) c.scen, LOG, 'UniformOutput', false);
for panel = 1:2
    subplot(2,2,panel); hold on;
    sname = ifelse(panel==1, 'dry, 80 km/h', 'ice, 80 km/h');
    idx = find(strcmp(names, sname));
    xr = linspace(0, 120, 500);
    plot(xr, dlc_ref(xr, cfg), 'k:', 'LineWidth', 1.2);
    for j = 1:4
        o = LOG{idx(j)}.out;
        plot(o.X, o.Y, '-', 'Color', cols(j,:), 'LineWidth', 1.5);
    end
    grid on; xlabel('X (m)'); ylabel('Y (m)'); xlim([0 120]); ylim([-1 4.5]);
    title(sname);
    if panel == 1, legend([{'nominal path'}, ctrls], 'Location','southeast'); end
end
subplot(2,2,3); hold on;
idx = find(strcmp(names, 'ice, 80 km/h'));
for j = 1:4
    o = LOG{idx(j)}.out;
    plot(o.t, rad2deg(o.beta), '-', 'Color', cols(j,:), 'LineWidth', 1.5);
end
plot([0 cfg.Tend], [cfg.bmax cfg.bmax], 'k--'); grid on;
xlabel('t (s)'); ylabel('sideslip \beta (deg)'); title('ice, 80 km/h: sideslip (dashed = 8 deg bound)');
subplot(2,2,4);
S = reshape(T.shift_achieved_m, 4, 4)';       % rows: scenarios, cols: controllers
bar(S); hold on; plot([0.5 4.5], [3.5 3.5], 'k--'); grid on;
set(gca,'XTickLabel', {'dry 60','dry 80','ice 60','ice 80'});
ylabel('lane shift achieved (m)'); title('Lateral shift achieved (3.5 m ideal)');
legend(ctrls, 'Location','southwest');
exportgraphics(fig, fullfile(root,'results','figures','10_dlc_mpc.png'),'Resolution',150);
close(fig);
fprintf('\nWrote results/data/10_dlc_mpc_metrics.csv, 10_dlc_mpc_histories.csv, results/figures/10_dlc_mpc.png\n');

%% ================= local functions =================
function out = run_dlc(u, mu, ctrl, cfg)
%RUN_DLC  Closed loop: controller updates every Tc; steer is held between updates.
p = cfg.p;
x = [u; 0; 0; 0; 0; 0; 0; 0];
nsteps = round(cfg.Tend/cfg.Tc);
mu_model = NaN;
if ctrl == 2, mu_model = 0.85; elseif ctrl >= 3, mu_model = mu; end
M = [];
if ctrl > 1, M = mpc_setup(u, mu_model, cfg); end
Uw = zeros(cfg.N,1);
out.t = zeros(nsteps+1,1); out.X = out.t; out.Y = out.t; out.psi = out.t;
out.delta = out.t; out.ay = out.t; out.beta = out.t;
out.dkin = 0; if ctrl > 1, out.dkin = M.dkin; end
out.cfg = cfg;
for k = 0:nsteps
    t = k*cfg.Tc;
    if k < nsteps
        if ctrl == 1
            delta = pursuit(x, u, cfg);
        else
            [delta, Uw] = mpc_step(M, x, u, cfg, Uw);
        end
    else
        delta = out.delta(k);
    end
    sc = make_scenario(p, 'tire', 'mf', 'mu', mu, 'delta', @(tt) delta);
    xd = bicycle_nl(t, x, p, sc);
    out.t(k+1) = t; out.X(k+1) = x(5); out.Y(k+1) = x(6); out.psi(k+1) = x(4);
    out.delta(k+1) = delta; out.ay(k+1) = xd(2) + u*x(3); out.beta(k+1) = atan2(x(2), u);
    if k < nsteps
        [~, Xseg] = simulate_fixed(@(tt,xx) bicycle_nl(tt, xx, p, sc), x, 0, cfg.Tc, cfg.dt_sim, 'rk4');
        x = Xseg(end,:).';
    end
end
end

function delta = pursuit(x, u, cfg)
%PURSUIT  Pure pursuit toward a reference point ahead (no tire or friction model).
X = x(5); Y = x(6); psi = x(4);
Ld = 8 + 0.8*u;
Xt = X + Ld; Yt = dlc_ref(Xt, cfg);
alpha = atan2(Yt - Y, Xt - X) - psi;
dist = hypot(Xt - X, Yt - Y);
delta = atan(2*cfg.L*sin(alpha)/dist);
delta = min(max(delta, -cfg.dlim), cfg.dlim);
end

function M = mpc_setup(u, mu_model, cfg)
%MPC_SETUP  Discrete linear bicycle (states v, r, psi, Y) and stacked prediction matrices.
p = cfg.p; N = cfg.N; Tc = cfg.Tc;
s = mu_model/0.85;                                   % stiffness scales with mu (MF, B at reference load)
Cf = s*p.Cf; Cr = s*p.Cr; m = p.m; Iz = p.Iz; a = p.a; b = p.b;
a11 = -(Cf + Cr)/(m*u);  a12 = -(a*Cf - b*Cr)/(m*u) - u;
a21 = -(a*Cf - b*Cr)/(Iz*u);  a22 = -(a^2*Cf + b^2*Cr)/(Iz*u);
b1 = Cf/m; b2 = a*Cf/Iz;
Ac = [a11 a12 0 0; a21 a22 0 0; 0 1 0 0; 1 0 u 0];
Bc = [b1; b2; 0; 0];
E = expm([Ac, Bc; zeros(1,5)]*Tc);
Ad = E(1:4,1:4); Bd = E(1:4,5);
cY = [0 0 0 1]; cpsi = [0 0 1 0]; cV = [1 0 0 0]; ca = [a11, a12 + u, 0, 0];
GY = zeros(N); Gp = zeros(N); GV = zeros(N); Ga = zeros(N);
for k = 1:N
    for q = 1:k
        GY(k,q) = cY*Ad^(k-q)*Bd;
        Gp(k,q) = cpsi*Ad^(k-q)*Bd;
        GV(k,q) = cV*Ad^(k-q)*Bd;
    end
end
for r = 1:N
    for q = 1:r-1
        Ga(r,q) = ca*Ad^(r-1-q)*Bd;
    end
    Ga(r,r) = b1;
end
M.Ad = Ad; M.ca = ca; M.GY = GY; M.Gp = Gp; M.GV = GV; M.Ga = Ga; M.N = N; M.u = u;
M.amax = cfg.kappa*mu_model*cfg.g;
M.vb = u*tan(deg2rad(cfg.bmax));
M.dmax = cfg.dlim;
M.dkin = M.amax*cfg.L/u^2;                           % reported only
H = 2*(cfg.qY*(GY.'*GY) + cfg.qpsi*(Gp.'*Gp) + cfg.rho*(Ga.'*Ga) + cfg.rhob*(GV.'*GV)) + 2*cfg.R*eye(N);
M.Lip = max(eig((H + H.')/2));
end

function [delta, Unext] = mpc_step(M, x, u, cfg, Uw)
%MPC_STEP  One receding-horizon solve: tracking + effort + hinge(ay limit) + hinge(sideslip).
N = M.N;
z0 = [x(2); x(3); x(4); x(6)];                       % [v; r; psi; Y]
Z = zeros(4, N+1); Z(:,1) = z0;
for k = 1:N, Z(:,k+1) = M.Ad*Z(:,k); end
Yfree = Z(4,2:N+1).';
pfree = Z(3,2:N+1).';
Vfree = Z(1,2:N+1).';
afree = (M.ca*Z(:,1:N)).';
Xk = x(5) + u*cfg.Tc*(1:N).';
Yref = dlc_ref(Xk, cfg);
psiref = atan(dlc_slope(Xk, cfg));
Ux = Uw; Uy = Uw; tm = 1;
for it = 1:cfg.iters
    Ap = afree + M.Ga*Uy;
    h = max(0, abs(Ap) - M.amax);
    Vp = Vfree + M.GV*Uy;
    hv = max(0, abs(Vp) - M.vb);
    eY = Yfree + M.GY*Uy - Yref;
    ep = pfree + M.Gp*Uy - psiref;
    grad = 2*cfg.qY*(M.GY.'*eY) + 2*cfg.qpsi*(M.Gp.'*ep) + 2*cfg.R*Uy ...
         + 2*cfg.rho*(M.Ga.'*(h.*sign(Ap))) + 2*cfg.rhob*(M.GV.'*(hv.*sign(Vp)));
    Unew = min(max(Uy - grad/M.Lip, -M.dmax), M.dmax);
    tn = (1 + sqrt(1 + 4*tm^2))/2;
    Uy = Unew + ((tm - 1)/tn)*(Unew - Ux);
    Ux = Unew; tm = tn;
end
delta = Ux(1);
Unext = [Ux(2:end); Ux(end)];
end

function y = dlc_ref(X, cfg)
y = (cfg.W/2)*(tanh(cfg.k*(X - cfg.X1)) - tanh(cfg.k*(X - cfg.X2)));
end

function s = dlc_slope(X, cfg)
s = (cfg.W*cfg.k/2)*(sech(cfg.k*(X - cfg.X1)).^2 - sech(cfg.k*(X - cfg.X2)).^2);
end

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
