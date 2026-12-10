function [A, Bd] = bicycle_linear(p, u)
%BICYCLE_LINEAR  Report eqs. (4)-(5): x = [v; r] (lateral speed, yaw rate) at fixed u.
%   x' = A x + Bd*delta,  with linear tires F = -C*alpha (per axle).
m = p.m; a = p.a; b = p.b; Cf = p.Cf; Cr = p.Cr; Iz = p.Iz;
A  = [-(Cf+Cr)/(m*u),         -(a*Cf-b*Cr)/(m*u) - u;
      -(a*Cf-b*Cr)/(Iz*u),    -(a^2*Cf+b^2*Cr)/(Iz*u)];
Bd = [Cf/m; a*Cf/Iz];
end
