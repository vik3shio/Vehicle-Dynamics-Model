%% run_08_ekf_friction.m
% Insight: navigation and state estimation (report: integration with autonomous algorithms).
% A production car does not measure sideslip beta or road friction mu directly. An extended
% Kalman filter (EKF) estimates x = [v; r; mu] from a yaw-rate gyro (r) and a lateral
% accelerometer (ay); wheel speed u and steering angle are known. Truth is the nonlinear Magic
% Formula bicycle with friction dropping from dry (0.85) to ice (0.20) at t = 12 s.
% Two maneuvers: a steering sweep (tires are excited, so mu is inferred from the tire response)
% and a straight line (no lateral excitation, so mu is unobservable).
% Filters compared: (1) plain EKF; (2) EKF with a persistence-of-excitation gate that freezes mu
% when the predicted tire slip is below 0.01 rad; (3) baseline that keeps mu fixed at 0.85.
% Model caveat: truth and filter share the same model (perfect-model test). Model mismatch is
% studied in run_11.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params();
u = 60/3.6; Ttot = 30; t_switch = 12; mu_dry = 0.85; mu_ice = 0.20;
sig_r = 0.5*pi/180;          % gyro noise (rad/s)
sig_a = 0.10;                % accelerometer noise (m/s^2)
dt_ekf = 0.01; dt_sim = 0.005;

maneuvers = {'steer sweep (excites tires)', @(t) 0.03*sin(2*pi*0.4*t); ...
             'straight line (no excitation)', @(t) 0*t};
tags = {'sweep', 'straight'};
res = cell(size(maneuvers,1),1);
rng(7);
for mv = 1:size(maneuvers,1)
    dl = maneuvers{mv,2};
    % ---- truth: dry for t < 12 s, ice afterwards ----
    sc1 = make_scenario(p,'tire','mf','mu',mu_dry,'delta',dl);
    sc2 = make_scenario(p,'tire','mf','mu',mu_ice,'delta',dl);
    x0 = [u;0;0;0;0;0;0;0];
    [t1, X1] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc1), x0, 0, t_switch, dt_sim, 'rk4');
    [t2, X2] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc2), X1(end,:).', t_switch, Ttot, dt_sim, 'rk4');
    t = [t1; t2(2:end)];
    X = [X1; X2(2:end,:)];
    mu_true = mu_dry*(t < t_switch) + mu_ice*(t >= t_switch);
    % ---- sensor samples at 100 Hz ----
    idx  = 1:round(dt_ekf/dt_sim):numel(t);
    ts   = t(idx);
    mu_s = mu_true(idx);
    v_true = X(idx,2);
    r_true = X(idx,3);
    ay_true = zeros(size(ts));
    for k = 1:numel(ts)                       % exact lateral acceleration from the model
        sck = make_scenario(p,'tire','mf','mu',mu_s(k),'delta',dl);
        xd = bicycle_nl(ts(k), X(idx(k),:).', p, sck);
        ay_true(k) = xd(2) + u*X(idx(k),3);
    end
    z_r = r_true + sig_r*randn(size(ts));
    z_a = ay_true + sig_a*randn(size(ts));
    dls = arrayfun(dl, ts);
    % ---- three filters ----
    [xh, Ph] = run_ekf(p, u, z_r, z_a, dls, dt_ekf, true,  false);   % plain EKF
    [xg, Pg] = run_ekf(p, u, z_r, z_a, dls, dt_ekf, true,  true);    % EKF with excitation gate
    [xb, ~ ] = run_ekf(p, u, z_r, z_a, dls, dt_ekf, false, false);   % fixed mu = 0.85
    beta_true = atan2(v_true, u);
    beta_h = atan2(xh(:,1), u);
    beta_g = atan2(xg(:,1), u);
    beta_b = atan2(xb(:,1), u);
    sig_h = sqrt(squeeze(Ph(3,3,:)));
    sig_g = sqrt(squeeze(Pg(3,3,:)));
    % ---- metrics ----
    post = ts > t_switch + 2;
    dry  = ts > 1 & ts < t_switch;
    ice  = ts > t_switch + 2;
    rmse = @(a,b) sqrt(mean((a(:)-b(:)).^2));
    cov_h = @(w) 100*mean(abs(mu_s(w)-xh(w,3)) <= 2*sig_h(w));
    cov_g = @(w) 100*mean(abs(mu_s(w)-xg(w,3)) <= 2*sig_g(w));
    k11 = find(ts >= 11, 1);
    fprintf('\n%s\n', maneuvers{mv,1});
    fprintf('  sideslip RMSE after switch (deg): plain EKF %.2f | gated EKF %.2f | fixed-mu %.2f\n', ...
        rad2deg(rmse(beta_true(post),beta_h(post))), rad2deg(rmse(beta_true(post),beta_g(post))), ...
        rad2deg(rmse(beta_true(post),beta_b(post))));
    fprintf('  mu at t = 11 s (true 0.85): plain %.3f +/- %.3f | gated %.3f +/- %.3f\n', ...
        xh(k11,3), sig_h(k11), xg(k11,3), sig_g(k11));
    fprintf('  2-sigma coverage of mu, dry phase: plain %.0f%% | gated %.0f%%\n', cov_h(dry), cov_g(dry));
    fprintf('  2-sigma coverage of mu, ice phase: plain %.0f%% | gated %.0f%%\n', cov_h(ice), cov_g(ice));
    fprintf('  mu settling time after switch (last |error| >= 0.05): plain %s s | gated %s s\n', ...
        settle_str(ts, xh(:,3), t_switch, mu_ice), settle_str(ts, xg(:,3), t_switch, mu_ice));
    res{mv} = struct('name', maneuvers{mv,1}, 't', ts, 'beta_true', beta_true, 'beta_g', beta_g, ...
        'beta_b', beta_b, 'mu_true', mu_s, 'mu_h', xh(:,3), 'mu_g', xg(:,3), 'sig_g', sig_g);
    writetable(table(ts, rad2deg(beta_true), rad2deg(beta_h), rad2deg(beta_g), rad2deg(beta_b), ...
        mu_s, xh(:,3), xg(:,3), sig_h, sig_g, z_a, z_r, ...
        'VariableNames', {'t_s','beta_true_deg','beta_plain_deg','beta_gated_deg','beta_fixedmu_deg', ...
        'mu_true','mu_plain','mu_gated','sigma_plain','sigma_gated','ay_meas','r_meas'}), ...
        fullfile(root,'results','data',sprintf('08_ekf_%s.csv', tags{mv})));
end

%% Figure
fig = figure('Position',[100 100 1100 720],'Color','w');
for mv = 1:2
    R = res{mv};
    subplot(2,2,(mv-1)*2+1); hold on;
    h1 = plot(R.t, rad2deg(R.beta_true), 'k-', 'LineWidth', 1.6);
    h2 = plot(R.t, rad2deg(R.beta_g), 'b--', 'LineWidth', 1.4);
    h3 = plot(R.t, rad2deg(R.beta_b), 'r:', 'LineWidth', 1.6);
    grid on; xlabel('t (s)'); ylabel('sideslip \beta (deg)');
    legend([h1 h2 h3], {'truth','EKF with excitation gate','baseline (\mu = 0.85)'}, 'Location','southwest');
    title(R.name, 'Interpreter','none');
    subplot(2,2,(mv-1)*2+2); hold on;
    fill([R.t; flipud(R.t)], [R.mu_g+2*R.sig_g; flipud(R.mu_g-2*R.sig_g)], [0.3 0.3 1], ...
        'FaceAlpha', 0.15, 'EdgeColor','none');
    h1 = plot(R.t, R.mu_true, 'k-', 'LineWidth', 1.6);
    h2 = plot(R.t, R.mu_h, 'Color', [0.85 0.33 0.1], 'LineStyle', '--', 'LineWidth', 1.2);
    h3 = plot(R.t, R.mu_g, 'b-', 'LineWidth', 1.4);
    grid on; xlabel('t (s)'); ylabel('friction \mu'); ylim([0 1]);
    legend([h1 h2 h3], {'truth','plain EKF','gated EKF (\pm2\sigma band)'}, 'Location','east');
    title('Friction estimate');
end
exportgraphics(fig, fullfile(root,'results','figures','08_ekf_sideslip_friction.png'),'Resolution',150);
close(fig);
fprintf('\nWrote results/data/08_ekf_*.csv and results/figures/08_ekf_sideslip_friction.png\n');

%% ---- local functions ----
function [X, P] = run_ekf(p, u, zr, za, dls, dt, estimate_mu, gate)
%RUN_EKF  Extended Kalman filter with x = [v; r; mu].
%   estimate_mu = false keeps mu at 0.85. gate = true freezes the mu update whenever the
%   predicted tire slip angles are below a_slip, i.e. the tires are not loaded, so mu cannot be
%   A gate on measured or predicted ay deadlocks on ice, where ay is small by physics; slip is the test.
a_slip = 0.01;                                   % predicted tire slip (rad, about 0.6 deg)
N = numel(zr);
X = zeros(N,3); P = zeros(3,3,N);
x  = [0; 0; 0.6];
Pk = diag([0.1^2, 0.05^2, 0.3^2]);
if ~estimate_mu, x(3) = 0.85; Pk(3,3) = 1e-12; end
sig_v = 0.02; sig_rw = 0.002; sig_mu = 0.02;      % process noise densities (per sqrt(s))
Q = diag([sig_v^2, sig_rw^2, sig_mu^2])*dt;
if ~estimate_mu, Q(3,3) = 0; end
R = diag([(0.5*pi/180)^2, 0.10^2]);
for k = 1:N
    dl = dls(k);
    fun = @(xx) f_aug(xx, dl, u, p);
    xp = step_rk4(fun, x, dt);
    F = zeros(3);
    for j = 1:3
        h = 1e-6; dx = zeros(3,1); dx(j) = h;
        F(:,j) = (step_rk4(fun, x+dx, dt) - step_rk4(fun, x-dx, dt))/(2*h);
    end
    Pk = F*Pk*F' + Q;
    x = xp;
    hx = hfun_eval(x, dl, u, p);
    H = zeros(2,3);
    for j = 1:3
        h = 1e-6; dx = zeros(3,1); dx(j) = h;
        H(:,j) = (hfun_eval(x+dx, dl, u, p) - hfun_eval(x-dx, dl, u, p))/(2*h);
    end
    alf_p = atan2(x(1) + p.a*x(2), u) - dl;
    alr_p = atan2(x(1) - p.b*x(2), u);
    if gate && estimate_mu && max(abs(alf_p), abs(alr_p)) < a_slip
        H(:,3) = 0; Pk(3,1:2) = 0; Pk(1:2,3) = 0;   % no excitation: mu is not updated
    end
    S = H*Pk*H' + R;
    K = Pk*H'/S;
    x = x + K*([zr(k); za(k)] - hx);
    IKH = eye(3) - K*H;
    Pk = IKH*Pk*IKH' + K*R*K';
    if estimate_mu, x(3) = min(max(x(3), 0.05), 1.2); end
    X(k,:) = x.'; P(:,:,k) = Pk;
end
end

function dx = f_aug(x, dl, u, p)
%F_AUG  Time derivative of [v; r; mu] from the nonlinear bicycle at fixed speed u.
sc = make_scenario(p,'tire','mf','mu',x(3),'delta',@(t) dl);
xd = bicycle_nl(0, [u; x(1); x(2); 0; 0; 0; 0; 0], p, sc);
dx = [xd(2); xd(3); 0];
end

function h = hfun_eval(x, dl, u, p)
%HFUN_EVAL  Predicted measurements [r; ay] from the state.
sc = make_scenario(p,'tire','mf','mu',x(3),'delta',@(t) dl);
xd = bicycle_nl(0, [u; x(1); x(2); 0; 0; 0; 0; 0], p, sc);
h = [x(2); xd(2) + u*x(2)];
end

function xn = step_rk4(f, x, dt)
k1 = f(x); k2 = f(x+dt/2*k1); k3 = f(x+dt/2*k2); k4 = f(x+dt*k3);
xn = x + dt/6*(k1+2*k2+2*k3+k4);
end

function s = settle_str(ts, m, t_switch, mu_ice)
%SETTLE_STR  Time after the switch from which |m - mu_ice| stays below 0.05 (NaN text if never).
after = find(ts > t_switch & abs(m - mu_ice) >= 0.05);
if isempty(after)
    s = '0.0';
elseif after(end) == numel(ts)
    s = 'never';
else
    s = sprintf('%.1f', ts(after(end)+1) - t_switch);
end
end
