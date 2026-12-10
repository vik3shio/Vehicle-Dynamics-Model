function [t, X] = simulate_fixed(f, x0, t0, t1, dt, method)
%SIMULATE_FIXED  Fixed-step integration of x' = f(t,x).
%   method: 'euler' (explicit Euler, order 1) or 'rk4' (classical RK4, order 4).
%   Returns t (N x 1) and X (N x n).
t = (t0:dt:t1).';
N = numel(t);
n = numel(x0);
X = zeros(N, n);
X(1,:) = x0(:).';
x = x0(:);
for k = 1:N-1
    tk = t(k);
    switch lower(method)
        case 'euler'
            x = x + dt*f(tk, x);
        case 'rk4'
            k1 = f(tk,        x);
            k2 = f(tk+dt/2,   x + dt/2*k1);
            k3 = f(tk+dt/2,   x + dt/2*k2);
            k4 = f(tk+dt,     x + dt*k3);
            x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        otherwise
            error('simulate_fixed:method', 'unknown method %s', method);
    end
    X(k+1,:) = x.';
end
end
