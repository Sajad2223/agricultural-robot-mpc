function dX = plantRhs(X, uAct, g, P)
%PLANTRHS Validation ("truth") vehicle model, vectorised over columns.
%   X    7-by-n  [x; y; psi; v; r; ua_v; ua_r]
%   uAct 2-by-n  rate-limited, saturated actuator commands [m/s; rad/s]
%   g    2-by-n  local terrain factors [traction; turning effectiveness]
%   P    struct of 1-by-n parameter rows (see sampleTheta)
%
% Manuscript Eqs. (pose_dynamics)-(yaw_dynamics): first-order actuators, a
% skid-steer drivetrain with turning-induced speed loss and speed-induced
% yaw damping, and sideslip proportional to lateral acceleration.

psi = X(3,:); v = X(4,:); r = X(5,:); uaV = X(6,:); uaR = X(7,:);
vy = -P.slip .* v .* r;                       % sideslip velocity (outward)
c = cos(psi); s = sin(psi);
dX = [ v.*c - vy.*s;
       v.*s + vy.*c;
       r + P.bias;
       (-v + P.Kv .* g(1,:) .* uaV) ./ P.tauV - P.cvr .* abs(r) .* v;
       (-r + P.Kr .* g(2,:) .* uaR) ./ P.tauR - P.crv .* abs(v) .* r;
       (P.aV .* uAct(1,:) - uaV) ./ P.tauAv;
       (P.aR .* uAct(2,:) - uaR) ./ P.tauAr ];
end
