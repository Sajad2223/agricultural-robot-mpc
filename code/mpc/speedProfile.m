function path = speedProfile(cfg, path, vCruise, env, stopAtEnd)
%SPEEDPROFILE Desired speed along a path: cruise speed capped by the
% envelope at the reference curvature, made feasible for the planned
% deceleration (backward pass) and acceleration (forward pass).
lim = cfg.lim;
if nargin < 5, stopAtEnd = true; end
lvl = [];
if isfield(path, 'level'), lvl = path.level; end   % envelope-family level along the path
v = min(vCruise, envCap(env, path.kappa, lvl));
v = max(v, lim.vMin);
isCreep = false(size(v));
if stopAtEnd                       % creep at vMin over the final approach
    isCreep(path.s >= path.s(end) - cfg.hyb.creepDist) = true;
    v(isCreep) = lim.vMin;
end
vRaw = v;
aDec = cfg.mpc.aDec; aAcc = lim.dvMax / cfg.Tmpc; ds = path.ds;
for i = numel(v)-1:-1:1
    v(i) = min(v(i), sqrt(v(i+1)^2 + 2*aDec*ds));
end
vBack = v;
for i = 2:numel(v)
    v(i) = min(v(i), sqrt(v(i-1)^2 + 2*aAcc*ds));
end
path.vDes = v; path.vCruise = vCruise; path.stopAtEnd = stopAtEnd;
% kept for adaptProfile: cap before the passes, after the backward pass,
% the creep zone, and the samples needed to brake from vMax to vMin
path.vRaw = vRaw; path.vBack = vBack; path.isCreep = isCreep;
path.nBrake = ceil((lim.vMax^2 - lim.vMin^2) / (2*aDec*ds)) + 1;
end
