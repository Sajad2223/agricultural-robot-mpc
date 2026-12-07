function [A, B, E] = mpcModel(mp, v, T)
%MPCMODEL Path-error prediction model at frozen speed v.
%   x = [e_y; e_psi; kappa_a],  u = kappa_cmd,  w = kappa_ref
%   x+ = A x + B u + E w
% kappa_a is the realized curvature behind the first-order servo lag; the
% heading update uses its exact average over the sample.
A = [1, T*v, 0;
     0, 1,   T*v*mp.b;
     0, 0,   mp.a];
B = [0; T*v*(1 - mp.b); 1 - mp.a];
E = [0; -T*v; 0];
end
