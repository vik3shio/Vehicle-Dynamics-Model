%% run_09_ml_friction.m
% Insight: machine learning for friction estimation (report: future applications).
% Two learners are implemented in base MATLAB because the Statistics & ML and Deep Learning
% toolboxes are not available here: (1) a 1-hidden-layer tanh MLP trained with Adam and cosine
% learning-rate decay; (2) kernel ridge regression with an RBF kernel (hyper-parameters picked on
% a held-out set of episodes). A constant predictor (training mean) is the reference.
% Data: nonlinear Magic Formula bicycle with random friction, speed, steering amplitude and
% frequency, and a tire-stiffness scale. Features are computed from 2 s windows of signals a
% vehicle already measures (wheel speed, steer command, gyro yaw rate, lateral accelerometer),
% with sensor noise added.
% Tests: in-distribution (ID); out-of-distribution tire stiffness (Cf, Cr x0.7, outside the
% training range 0.8-1.2); low excitation (steer amplitude 0.002-0.008 rad).
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p0 = vehicle_params();
Lw = p0.a + p0.b;

[Xtr,  ytr,  gtr] = make_set(p0, 600, 'train', 91);
[Xid,  yid,  ~  ] = make_set(p0, 150, 'id',    92);
[Xood, yood, ~  ] = make_set(p0, 150, 'ood',   93);
[Xlo,  ylo,  ~  ] = make_set(p0, 100, 'low',   94);
fprintf('windows: train %d | ID %d | OOD %d | low-excitation %d\n', numel(ytr), numel(yid), numel(yood), numel(ylo));

% ---- standardize with training statistics only ----
mx = mean(Xtr); sx = std(Xtr);
Ztr = (Xtr - mx)./sx; Zid = (Xid - mx)./sx; Zood = (Xood - mx)./sx; Zlo = (Xlo - mx)./sx;

% ---- kernel ridge: choose (ell, lambda) on episodes held out from training ----
isval = gtr > 480;
best = inf;
for ell = [0.5 1 2]
    for lam = [1e-3 1e-2 1e-1]
        a = krr_fit(Ztr(~isval,:), ytr(~isval), ell, lam);
        e = sqrt(mean((krr_pred(a, Ztr(isval,:)) - ytr(isval)).^2));
        if e < best, best = e; ell_b = ell; lam_b = lam; end
    end
end
fprintf('kernel ridge: selected ell = %.1f, lambda = %g (validation RMSE %.3f)\n', ell_b, lam_b, best);
krr = krr_fit(Ztr, ytr, ell_b, lam_b);

% ---- MLP (fixed hyper-parameters chosen a priori) ----
mlp = train_mlp(Ztr, ytr, 16, 300, 0.01, 1e-4, 5);
fprintf('MLP: 16 tanh units, 300 epochs, Adam (lr 0.01 cosine), L2 1e-4\n');
fprintf('training-set RMSE: MLP %.3f | KRR %.3f | constant %.3f\n', ...
    rmse(mlp_pred(mlp, Ztr), ytr), rmse(krr_pred(krr, Ztr), ytr), rmse(mean(ytr)*ones(size(ytr)), ytr));

% ---- evaluation ----
sets = {'in-distribution', Zid, yid; 'OOD tire stiffness x0.7', Zood, yood; 'low excitation', Zlo, ylo};
names = {'constant (train mean)', 'kernel ridge (RBF)', 'MLP (16 tanh)'};
rows = {};
pred_store = cell(size(sets,1),3);
for s = 1:size(sets,1)
    Z = sets{s,2}; y = sets{s,3};
    P = {mean(ytr)*ones(size(y)), krr_pred(krr, Z), mlp_pred(mlp, Z)};
    for m = 1:3
        pm = min(max(P{m}, 0.05), 1.0);
        pred_store{s,m} = pm;
        e = pm - y;
        rows(end+1,:) = {sets{s,1}, names{m}, rmse(pm, y), mean(abs(e)), mean(e), 100*mean(abs(e) < 0.10)}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'test_set','model','RMSE','MAE','bias','pct_within_0p10'});
fprintf('\n%-26s %-22s %6s %6s %7s %10s\n', 'test set', 'model', 'RMSE', 'MAE', 'bias', 'within 0.1');
for i = 1:height(T)
    fprintf('%-26s %-22s %6.3f %6.3f %+7.3f %9.0f%%\n', T.test_set{i}, T.model{i}, T.RMSE(i), T.MAE(i), T.bias(i), T.pct_within_0p10(i));
end
writetable(T, fullfile(root,'results','data','09_ml_friction_metrics.csv'));

% ---- figure ----
fig = figure('Position',[100 100 1150 720],'Color','w');
for s = 1:3
    subplot(2,2,s); hold on;
    plot([0.1 1], [0.1 1], 'k--', 'LineWidth', 1);
    plot(sets{s,3}, pred_store{s,2}, '.', 'Color', [0.1 0.5 0.1], 'MarkerSize', 6);
    plot(sets{s,3}, pred_store{s,3}, '.', 'Color', [0.2 0.3 0.9], 'MarkerSize', 6);
    axis([0 1 0 1]); axis square; grid on;
    xlabel('true \mu'); ylabel('estimated \mu'); title(sets{s,1});
    if s == 1, legend({'ideal','kernel ridge','MLP'}, 'Location','southeast'); end
end
subplot(2,2,4);
R = reshape(T.RMSE, 3, 3)';            % rows: test sets, cols: models
bar(R); grid on; set(gca,'XTickLabel', {'ID','OOD','low exc.'});
ylabel('RMSE in \mu'); ylim([0 0.4]); legend(names, 'Location','northwest'); title('Friction-estimation error');
exportgraphics(fig, fullfile(root,'results','figures','09_ml_friction.png'),'Resolution',150);
close(fig);
fprintf('\nWrote results/data/09_ml_friction_metrics.csv and results/figures/09_ml_friction.png\n');

%% ================= local functions =================
function [X, y, grp] = make_set(p0, n_ep, kind, seed)
%MAKE_SET  Simulate random episodes and cut 2 s feature windows (with sensor noise).
rng(seed);
dt = 0.01; Tend = 8; t0s = [1 2.5 4 5.5];
X = zeros(0,8); y = zeros(0,1); grp = zeros(0,1);
for e = 1:n_ep
    mu = 0.15 + 0.80*rand;
    u  = (30 + 70*rand)/3.6;
    if strcmp(kind,'low'), A = 0.002 + 0.006*rand; else, A = 0.01 + 0.05*rand; end
    f  = 0.2 + 0.8*rand;
    if strcmp(kind,'ood'), s = 0.7; else, s = 0.8 + 0.4*rand; end
    p = p0; p.Cf = s*p0.Cf; p.Cr = s*p0.Cr;
    dl = @(t) A*sin(2*pi*f*t);
    sc = make_scenario(p, 'tire', 'mf', 'mu', mu, 'delta', dl);
    [tt, Xs] = simulate_fixed(@(t,x) bicycle_nl(t,x,p,sc), [u;0;0;0;0;0;0;0], 0, Tend, dt, 'rk4');
    if any(~isfinite(Xs(:))) || max(abs(Xs(:,2))) > 30, continue; end   % skip diverged runs
    v = Xs(:,2); r = Xs(:,3);
    ay = gradient(v, dt) + u*r;
    dv = dl(tt);
    rn = r + (0.5*pi/180)*randn(size(r));              % gyro noise
    an = ay + 0.10*randn(size(ay));                    % accelerometer noise
    for k = 1:numel(t0s)
        i1 = round(t0s(k)/dt) + 1;
        i2 = i1 + round(2/dt) - 1;
        X(end+1,:) = window_feats(u, dv(i1:i2), rn(i1:i2), an(i1:i2), Lw_of(p0)); %#ok<AGROW>
        y(end+1,1) = mu; grp(end+1,1) = e; %#ok<AGROW>
    end
end
end

function L = Lw_of(p0)
L = p0.a + p0.b;
end

function f = window_feats(u, d, r, a, L)
%WINDOW_FEATS  Eight features from one window: speed, steer, yaw rate, lateral acceleration,
%   and the achieved-to-kinematic ratios (lateral acceleration and yaw gain).
rms_d = sqrt(mean(d.^2)) + 1e-6;
rms_r = sqrt(mean(r.^2));
rms_a = sqrt(mean(a.^2));
kin_a = u^2*rms_d/L;                  % kinematic lateral acceleration for this steer
kin_r = u*rms_d/L;                    % kinematic yaw rate for this steer
f = [u/(100/3.6), rms_d, max(abs(d)), rms_r, rms_a, max(abs(a)), rms_a/max(kin_a,1e-3), rms_r/max(kin_r,1e-4)];
end

function e = rmse(p, y)
e = sqrt(mean((p(:) - y(:)).^2));
end

function a = krr_fit(X, y, ell, lam)
%KRR_FIT  Kernel ridge regression with an RBF kernel (centred targets).
a.X = X; a.ell = ell; a.mu = mean(y);
K = rbf(X, X, ell);
a.alpha = (K + lam*eye(size(X,1))) \ (y - a.mu);
end

function yh = krr_pred(a, Z)
yh = a.mu + rbf(Z, a.X, a.ell)*a.alpha;
end

function K = rbf(A, B, ell)
D2 = sum(A.^2,2) + sum(B.^2,2)' - 2*(A*B');
K = exp(-max(D2,0)/(2*ell^2));
end

function net = train_mlp(X, y, H, epochs, lr0, lam, seed)
%TRAIN_MLP  One hidden tanh layer, linear output, MSE + L2, Adam with cosine decay (mini-batch 64).
rng(seed);
[n, d] = size(X);
net.W1 = randn(H, d)*sqrt(1/d);  net.b1 = zeros(H,1);
net.W2 = randn(1, H)*sqrt(1/H);  net.b2 = 0;
names = {'W1','b1','W2','b2'};
M = struct(); V = struct();
for q = 1:numel(names), M.(names{q}) = 0*net.(names{q}); V.(names{q}) = 0*net.(names{q}); end
b1a = 0.9; b2a = 0.999; eps_ = 1e-8; step = 0; bs = 64;
for ep = 1:epochs
    lr = lr0*0.5*(1 + cos(pi*(ep-1)/epochs));
    perm = randperm(n);
    for s0 = 1:bs:n
        ib = perm(s0:min(s0+bs-1, n));
        Xb = X(ib,:); yb = y(ib); m = numel(ib);
        Z1 = Xb*net.W1' + net.b1';                 % m x H
        A1 = tanh(Z1);
        yh = A1*net.W2' + net.b2;                  % m x 1
        dy = 2*(yh - yb)/m;
        g.W2 = dy'*A1 + 2*lam*net.W2;
        g.b2 = sum(dy);
        dZ1 = (dy*net.W2).*(1 - A1.^2);            % m x H
        g.W1 = dZ1'*Xb + 2*lam*net.W1;
        g.b1 = sum(dZ1, 1)';
        step = step + 1;
        for q = 1:numel(names)
            nm = names{q};
            M.(nm) = b1a*M.(nm) + (1-b1a)*g.(nm);
            V.(nm) = b2a*V.(nm) + (1-b2a)*g.(nm).^2;
            mh = M.(nm)/(1 - b1a^step);
            vh = V.(nm)/(1 - b2a^step);
            net.(nm) = net.(nm) - lr*mh./(sqrt(vh) + eps_);
        end
    end
end
end

function yh = mlp_pred(net, Z)
yh = tanh(Z*net.W1' + net.b1')*net.W2' + net.b2;
end
