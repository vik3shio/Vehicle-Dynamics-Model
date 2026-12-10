function uc = critical_speed(p)
%CRITICAL_SPEED  Speed where det(A)=0, i.e. one eigenvalue of the linear bicycle crosses zero.
%   Derived from det(A)=0:  uc^2 = L^2 Cf Cr / ( m (a Cf - b Cr) ).
%   Exists only for oversteer, a*Cf > b*Cr; otherwise the linear model is stable at all speeds.
d = p.a*p.Cf - p.b*p.Cr;
if d <= 0
    uc = Inf;
else
    uc = p.L*sqrt(p.Cf*p.Cr/(p.m*d));
end
end
