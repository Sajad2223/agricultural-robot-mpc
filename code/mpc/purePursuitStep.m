function [cmd, mem, info] = purePursuitStep(cfg, path, loc, pose, mem, env)
%PUREPURSUITSTEP Geometric baseline: pure-pursuit curvature toward a
% look-ahead point, the same desired speed profile and rate limits as the
% MPC, and the same envelope projection.
tStart = tic; lim = cfg.lim; Ld = cfg.pp.lookahead;
iT = min(numel(path.s), loc.idx + round(Ld / path.ds));
dx = path.x(iT) - pose(1); dy = path.y(iT) - pose(2);
d = max(hypot(dx, dy), 0.2);
alpha = wrapPi(atan2(dy, dx) - pose(3));
k = 2 * sin(alpha) / d;
k = min(max(k, mem.kPrev - lim.dkMax), mem.kPrev + lim.dkMax);
v = path.vDes(loc.idx);
v = min(max(v, mem.vPrev - lim.dvMax), mem.vPrev + lim.dvMax);
[v, k, projected] = projectCommand(cfg, env, v, k);
cmd = struct('v', v, 'kappa', k);
mem.vPrev = v; mem.kPrev = k;
info = struct('solveTime', toc(tStart), 'ok', true, 'projected', projected, ...
    'slackM', 0, 'slackC', 0);
end
