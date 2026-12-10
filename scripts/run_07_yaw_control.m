%% run_07_yaw_control.m
% Insight: active control (report: "integrating the model into ... active handling control").
% Direct yaw-moment control (DYC, e.g. brake-based torque vectoring) tracks a yaw-rate
% reference r_ref = g_r * delta, where g_r is the steady-state yaw gain of the linear model.
% Controllers: open loop, PI and PID (tuned with pidtune on the plant including a 50 ms
% brake-actuator lag), and LQI (linear-quadratic with integral action, actuator state included).
% Evaluation uses the NONLINEAR Magic Formula bicycle, so controller authority is limited
% by the friction available: DYC can move yaw moment between wheels but cannot make grip.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); g = p.g; L = p.L;
u = 80/3.6; tau_m = 0.05;
[A, Bd] = bicycle_linear(p, u);
Bm = [0; 1/p.Iz];                                    % yaw moment enters r' only
gr = -(A\Bd); gr = gr(2);                             % steady yaw gain r/delta (rad/s per rad)
fprintf('plant at 80 km/h: steady yaw gain r/delta = %.3f 1/s; static gain r/Mz = %.3e (rad/s)/(N m)\n', gr, -(A\Bm)'*[0;1]);

% ---- PI / PID via pidtune on G(s) = r/Mz * 1/(tau s + 1) ----
Gp = tf(ss(A, Bm, [0 1], 0)) * tf(1, [tau_m 1]);
cPI  = pidtune(Gp, 'PI');
cPID = pidtune(Gp, 'PID');
gPI  = struct('Kp', cPI.Kp, 'Ki', cPI.Ki, 'Kd', 0, 'Tf', 0.05);
gPID = struct('Kp', cPID.Kp, 'Ki', cPID.Ki, 'Kd', cPID.Kd, 'Tf', 0.05);
fprintf('PI  gains: Kp = %.1f (N m)/(rad/s), Ki = %.1f\n', gPI.Kp, gPI.Ki);
fprintf('PID gains: Kp = %.1f, Ki = %.1f, Kd = %.1f (N m s)/(rad/s)\n', gPID.Kp, gPID.Ki, gPID.Kd);

% ---- LQI with actuator state: x4 = [v; r; xi; m_act], xi' = -r (+ r_ref), m_act' = (Mz_cmd - m_act)/tau ----
A4 = [A(1,1) A(1,2) 0 0; A(2,1) A(2,2) 0 1/p.Iz; 0 -1 0 0; 0 0 0 -1/tau_m];
B4 = [0; 0; 0; 1/tau_m];
% Bryson's rule: weight = 1/(acceptable deviation)^2  ->  v: 1 m/s, r: 0.05 rad/s, xi: 0.02 rad s, m_act: 100 N m, Mz: 1000 N m
Q4 = diag([1, 400, 2500, 1e-4]); R4 = 1e-6;
K4 = lqr(A4, B4, Q4, R4);
fprintf('LQI gains K = [%s] (on v, r, xi, m_act)\n', num2str(K4, '%.3g '));
ctrl = struct('none', [], 'pi', gPI, 'pid', gPID, 'lqi', K4);

% ---- scenarios ----
dl_step = 0.02; t_step = 1.0; T = 10; dt = 0.002;
sc_list = {
  'dry, mu-split yaw event',   0.85, 'split'
  'ice, mu-split yaw event',   0.20, 'split'
  'dry, crosswind gust 12 m/s',0.85, 'gust' };
ctrl_names = {'none','pi','pid','lqi'};
results = struct();
rows = {};
for s = 1:size(sc_list,1)
    for c = 1:numel(ctrl_names)
        cn = ctrl_names{c};
        out = simulate_cl(p, u, sc_list{s,2}, sc_list{s,3}, ctrl.(cn), cn, gr, dl_step, t_step, T, dt, tau_m);
        m = metrics(out, t_step, sc_list{s,3}, sc_list{s,2});
        rows(end+1,:) = {sc_list{s,1}, cn, m.rms_err, m.peak_err, m.err_dist, m.rms_Mz, m.peak_Mz, m.util, m.beta_max}; %#ok<AGROW>
        results.(sprintf('s%d_%s', s, cn)) = out;
    end
end
Tc = cell2table(rows, 'VariableNames', {'scenario','controller','rms_yaw_err_radps','peak_yaw_err_radps','yaw_err_during_event_radps','rms_Mz_Nm','peak_Mz_Nm','peak_ay_over_mu_g','peak_sideslip_deg'});
disp(Tc);
writetable(Tc, fullfile(root,'results','data','07_yaw_control_metrics.csv'));

% ---- figures ----
fig = figure('Position',[100 100 1100 720],'Color','w');
for s = 1:2
    subplot(2,2,(s-1)*2+1); hold on;
    for cn = {'none','pid','lqi'}
        o = results.(sprintf('s%d_%s', s, cn{1}));
        plot(o.t, o.r, 'LineWidth', 1.4, 'DisplayName', cn{1});
    end
    plot(results.s1_none.t, results.s1_none.rref, 'k--', 'DisplayName', 'r_{ref}');
    grid on; xlabel('t (s)'); ylabel('yaw rate r (rad/s)'); legend('Location','northwest');
    title(sprintf('%s: yaw rate tracking', sc_list{s,1}), 'Interpreter','none');
    subplot(2,2,(s-1)*2+2); hold on;
    for cn = {'pid','lqi'}
        o = results.(sprintf('s%d_%s', s, cn{1}));
        plot(o.t, o.Mz, 'LineWidth', 1.4, 'DisplayName', cn{1});
    end
    grid on; xlabel('t (s)'); ylabel('DYC yaw moment (N m)'); legend('Location','best');
    title('Control effort (actuator-limited)');
end
exportgraphics(fig, fullfile(root,'results','figures','07_yaw_control.png'),'Resolution',150); close(fig);
fprintf('\nWrote results/data/07_yaw_control_metrics.csv and results/figures/07_yaw_control.png\n');

%% ---- local functions ----
function out = simulate_cl(p, u, mu, scen, ctl, cn, gr, dl_step, t_step, T, dt, tau_m)
%SIMULATE_CL  Closed loop: nonlinear bicycle + controller states + actuator lag.
%   The DYC yaw-moment authority is friction limited: |Mz| <= mu*m*g*track/4 (differential braking).
Mmax = mu*p.m*p.g*p.track/4;
sc0 = make_scenario(p, 'tire','mf','mu',mu,'fixed_u',true,'aero', strcmp(scen,'gust'));
Mdist = @(t) 800*((t >= 4) & (t < 5));                      % mu-split braking yaw event
gust  = @(t) 12*((t >= 4) & (t <= 5.5)).*0.5.*(1-cos(2*pi*(t-4)/1.5));
delta = @(t) dl_step*(t >= t_step);
f = @(t, z) rhs(t, z, p, sc0, cn, ctl, gr, delta, Mdist, gust, scen, tau_m, Mmax);
z0 = [u;0;0;0;0;0;0;0; 0;0;0];
[t, Z] = simulate_fixed(f, z0, 0, T, dt, 'rk4');
out.t = t; out.r = Z(:,3); out.v = Z(:,2);
out.rref = gr*delta(t);
out.Mz = Z(:,11);                            % controller (actuator) yaw moment, excluding disturbances
out.u = u;
end

function dz = rhs(t, z, p, sc0, cn, ctl, gr, delta, Mdist, gust, scen, tau_m, Mmax)
xb = z(1:8); xi = z(9); eta = z(10); ma = z(11);
r = xb(3); v = xb(2); dl = delta(t);
rref = gr*dl; e = rref - r;
dxi = e; deta = 0; mc_un = 0;
switch cn
    case 'none', mc_un = 0; dxi = 0;
    case 'pi',   mc_un = ctl.Kp*e + ctl.Ki*xi;
    case 'pid'
        mc_un = ctl.Kp*e + ctl.Ki*xi + (ctl.Kd/ctl.Tf)*(e - eta);
        deta = (e - eta)/ctl.Tf;
    case 'lqi'
        mc_un = -(ctl(1)*v + ctl(2)*r + ctl(3)*xi + ctl(4)*ma);
end
mc = max(min(mc_un, Mmax), -Mmax);
if abs(mc_un) > Mmax, dxi = 0; end                          % anti-windup: freeze integrator while saturated
dma = (mc - ma)/tau_m;
sc = sc0; sc.delta = @(tt) delta(tt);
sc.Mz = @(tt) ma + Mdist(tt);
if strcmp(scen,'gust'), sc.wind = gust; end
xd = bicycle_nl(t, xb, p, sc);
dz = [xd; dxi; deta; dma];
end

function m = metrics(out, t_step, scen, mu)
w = out.t >= 1.5;                                          % skip the initial transient
e = out.rref - out.r;
m.rms_err = sqrt(mean(e(w).^2));
m.peak_err = max(abs(e(w)));
dwin = out.t >= 4 & out.t <= 6;
m.err_dist = max(abs(e(dwin)));
m.rms_Mz = sqrt(mean(out.Mz(w).^2));
m.peak_Mz = max(abs(out.Mz));
ay = gradient(out.v, out.t) + out.u*out.r;          % true lateral acceleration a_y = v' + u r
m.util = max(abs(ay(out.t >= 1)))/(mu*9.81);       % share of the friction limit actually used
m.beta_max = max(abs(rad2deg(atan2(out.v, out.u))));
end
