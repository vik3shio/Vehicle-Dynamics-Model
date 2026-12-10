%% test_core.m  Unit checks for the baseline library. Run: run('tests/test_core.m')
setup_paths; nfail = 0;
p = vehicle_params();
check = @(name, ok) report_check(name, ok);

% 1. RK4 (textbook) is 4th order on x' = -x
f = @(t,x) -x;
[~,X1] = simulate_fixed(f,1,0,1,0.1,'rk4');  e1 = abs(X1(end)-exp(-1));
[~,X2] = simulate_fixed(f,1,0,1,0.05,'rk4'); e2 = abs(X2(end)-exp(-1));
check('RK4 error ratio ~ 2^4 when dt halves', abs(log2(e1/e2)-4) < 0.3);
[~,X3] = simulate_fixed(f,1,0,1,0.01,'euler'); [~,X4] = simulate_fixed(f,1,0,1,0.005,'euler');
check('Euler error halves when dt halves', abs(log2(abs(X3(end)-exp(-1))/abs(X4(end)-exp(-1)))-1) < 0.1);

% 2. Nonlinear model with linear tires and fixed u reproduces the linear state-space model
[A,Bd] = bicycle_linear(p, p.u0);
sc = make_scenario(p,'tire','linear','fixed_u',true,'delta',@(t) 1e-3);
x = [p.u0; 1e-3; 2e-3; 0; 0; 0; 0; 0];
xd = bicycle_nl(0, x, p, sc);
check('bicycle_nl == linear state-space (small signals)', norm(xd(2:3) - (A*[1e-3;2e-3] + Bd*1e-3)) < 1e-8);

% 3. Magic Formula small-angle slope equals the stiffness (nominal load, mu = mu0)
scm = make_scenario(p,'tire','mf');
Fs = tire_axle_force(1e-5, p.Fzf0, p.Fzf_ref, 0, p.Cf, scm, p);
check('MF initial slope equals Cf', abs(Fs/1e-5 - p.Cf)/p.Cf < 0.01);

% 4. Critical speed is a root of det(A)
uc = critical_speed(p); [Ac,~] = bicycle_linear(p, uc);
check('det(A) = 0 at critical speed', abs(det(Ac))/abs(det(bicycle_linear(p,uc/2))) < 1e-9);
check('critical speed matches report 228 km/h', abs(uc*3.6-228.1) < 0.2);

% 5. Friction table
check('road_condition ordering dry > wet > snow > ice', ...
    road_condition('dry') > road_condition('wet') && road_condition('wet') > road_condition('snow') && road_condition('snow') > road_condition('ice'));
check('winter compound beats summer on snow and ice', ...
    road_condition('snow','winter') > road_condition('snow','summer') && road_condition('ice','winter') > road_condition('ice','summer'));

fprintf('\n%d check(s) failed.\n', nfail);

function report_check(name, ok)
    if ok, fprintf('PASS  %s\n', name); else, fprintf('FAIL  %s\n', name); evalin('caller','nfail = nfail + 1;'); end
end
