%% run_06_numerics_stiff.m
% Insight: numerical integration of a stiff system. Real active-steering and
% direct-yaw systems add an actuator lag (time constant tau). That lag is a fast mode
% next to the slow vehicle modes, so explicit methods need small steps. This run
% measures stability limits, accuracy, and cost of Euler, RK4 and backward Euler,
% against the exact matrix-exponential solution of the linear augmented model.
setup_paths; set(0,'DefaultFigureVisible','off');
root = fileparts(which('setup_paths'));
p = vehicle_params(); u = 80/3.6; d = 0.02;
[A, Bd] = bicycle_linear(p, u);
Tend = 1.0;
for tau = [0.05 0.01]
    Aa = [A, Bd; 0 0 -1/tau];                 % augmented: z = [v; r; delta_act]
    Ba = [0; 0; 1/tau];
    lam = eig(Aa);
    fprintf('\n=== actuator tau = %.3f s: eigenvalues [%s]\n', tau, num2str(lam.', '%.2f '));
    fprintf('    stiffness ratio |lambda|max/|lambda|min = %.0f\n', max(abs(lam))/min(abs(lam)));
    fprintf('    explicit Euler stable for dt < %.4f s; RK4 stable for dt < %.4f s\n', 2/max(abs(lam)), 2.78/max(abs(lam)));
    z0 = zeros(3,1);
    zex = (expm(Aa*Tend) - eye(3))*(Aa\(Ba*d));     % exact z(T) from rest, step command d
    dts = [0.001 0.002 0.005 0.01 0.02 0.025 0.03 0.05 0.1];
    fprintf('    dt (s)  | Euler error   | RK4 error     | backward-Euler error | stable? (E/R/B)\n');
    rows = [];
    for dt = dts
        N = round(Tend/dt); dt = Tend/N;              % make the step divide T exactly
        [zE, okE] = march(@(z) Aa*z + Ba*d, z0, dt, N, 'euler');
        [zR, okR] = march(@(z) Aa*z + Ba*d, z0, dt, N, 'rk4');
        [zB, okB] = march_be(Aa, Ba*d, z0, dt, N);
        eE = norm(zE - zex)/norm(zex); eR = norm(zR - zex)/norm(zex); eB = norm(zB - zex)/norm(zex);
        okE = okE && eE < 1; okR = okR && eR < 1; okB = okB && eB < 1;   % error >= 1 means divergence
        fprintf('  %6.3f  | %13s | %13s | %20s | %s/%s/%s\n', dt, fmt(eE, okE), fmt(eR, okR), fmt(eB, okB), yn(okE), yn(okR), yn(okB));
        rows = [rows; tau, dt, eE, eR, eB, okE, okR, okB, 1, 4, 1]; %#ok<AGROW>
    end
    writetable(array2table(rows, 'VariableNames', {'tau_s','dt_s','err_euler','err_rk4','err_backward_euler','stable_euler','stable_rk4','stable_be','evals_euler','evals_rk4','evals_be'}), ...
        fullfile(root,'results','data',sprintf('06_stiff_tau%03d.csv', round(tau*1000))));
end

%% Figure: accuracy vs cost at tau = 0.01 s (relative error at T = 1 s)
tau = 0.01; Aa = [A, Bd; 0 0 -1/tau]; Ba = [0;0;1/tau];
zex = (expm(Aa*Tend) - eye(3))*(Aa\(Ba*d));
dts = logspace(-3.3, -1, 25);
eE = nan(size(dts)); eR = nan(size(dts)); eB = nan(size(dts));
for k = 1:numel(dts)
    N = round(Tend/dts(k)); dtk = Tend/N;
    [zE, okE] = march(@(z) Aa*z + Ba*d, zeros(3,1), dtk, N, 'euler');
    [zR, okR] = march(@(z) Aa*z + Ba*d, zeros(3,1), dtk, N, 'rk4');
    [zB, okB] = march_be(Aa, Ba*d, zeros(3,1), dtk, N);
    if okE, eE(k) = norm(zE-zex)/norm(zex); end
    if okR, eR(k) = norm(zR-zex)/norm(zex); end
    if okB, eB(k) = norm(zB-zex)/norm(zex); end
end
eE(eE >= 1) = NaN; eR(eR >= 1) = NaN; eB(eB >= 1) = NaN;
fig = figure('Position',[100 100 900 520],'Color','w');
loglog(dts, eE, 'b-o', 'LineWidth', 1.4, 'DisplayName', 'explicit Euler (1 eval/step)'); hold on;
loglog(dts, eR, 'g-s', 'LineWidth', 1.4, 'DisplayName', 'RK4 (4 evals/step)');
loglog(dts, eB, 'r-^', 'LineWidth', 1.4, 'DisplayName', 'backward Euler (1 solve/step)');
grid on; xlabel('step size dt (s)'); ylabel('relative error at T = 1 s');
title('Stiff actuator (tau = 10 ms): unstable (blank) above each method''s limit');
legend('Location','southeast');
exportgraphics(fig, fullfile(root,'results','figures','06_stiff_accuracy.png'),'Resolution',150); close(fig);
fprintf('\nWrote results/data/06_stiff_tau*.csv and results/figures/06_stiff_accuracy.png\n');

%% ---- local functions ----
function [Z, ok] = march(f, z0, dt, N, method)
Z = z0(:); ok = true; z = z0(:);
for n = 1:N
    switch method
        case 'euler'
            z = z + dt*f(z);
        case 'rk4'
            k1 = f(z); k2 = f(z+dt/2*k1); k3 = f(z+dt/2*k2); k4 = f(z+dt*k3);
            z = z + dt/6*(k1+2*k2+2*k3+k4);
    end
    if ~all(isfinite(z)) || norm(z) > 1e6, ok = false; break; end
end
Z = z;
end

function [Z, ok] = march_be(Aa, Bu, z0, dt, N)
%MARCH_BE  Backward Euler for the linear system z' = Aa z + Bu.
I = eye(size(Aa)); M = I - dt*Aa; ok = true; z = z0(:);
for n = 1:N
    z = M \ (z + dt*Bu);
    if ~all(isfinite(z)) || norm(z) > 1e6, ok = false; break; end
end
Z = z;
end

function s = fmt(e, ok)
if ok, s = sprintf('%.2e', e); else, s = 'UNSTABLE'; end
end

function s = yn(ok)
if ok, s = 'Y'; else, s = 'N'; end
end
