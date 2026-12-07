function [v, kappa, projected] = projectCommand(cfg, env, v, kappa, level)
%PROJECTCOMMAND Projection onto the (certified or static) speed-curvature
% envelope.  Speed is reduced at constant curvature, which preserves the
% commanded path geometry; curvature is clipped only when the command is
% not admissible even at the minimum path-mode speed.  `level` selects a
% member of an envelope family (see envCap); omit it for a single envelope.
if nargin < 5, level = []; end
lim = cfg.lim;
kappa = min(max(kappa, -lim.kappaMax), lim.kappaMax);
v0 = v; k0 = kappa;
kAbs = min(abs(kappa), env.kq(end));
cap = envCap(env, kAbs, level);
kMin = env.kCap(1);                     % largest curvature admissible at vMin
if ~isempty(level) && isfield(env, 'kCapFam')
    kMin = env.kCapFam(min(max(round(level), 0), size(env.kCapFam, 1) - 1) + 1, 1);
end
if cap < lim.vMin + 1e-9 && kAbs > kMin
    kappa = sign(kappa) * kMin;
    cap = lim.vMin;
end
v = min(max(min(v, cap), lim.vMin), lim.vMax);
projected = abs(v - v0) > 1e-9 || abs(kappa - k0) > 1e-9;
end
