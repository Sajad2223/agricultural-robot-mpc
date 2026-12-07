function [legs, info] = routeToLegs(cfg, field, xyPx, serviceOps, robotId, env)
%ROUTETOLEGS Convert two-layer route waypoints into trackable legs.
%
% Transit corners are rounded with circular fillets (path mode throughout);
% corners inside plant-row operation loops stay sharp and split the route
% into legs, so the robot stops and turns in place there.  Each leg gets a
% desired speed profile from the envelope `env`.
%   legs(i).path, .dwell [s before the leg], .target (rect id completed at
%   the leg end, 0 otherwise), .isLoop
f = cfg.farm; m2px = field.m2px;
P = xyPx / m2px;
keep = [true; vecnorm(diff(P, 1, 1), 2, 2) > 1e-6];
map = cumsum(keep); P = P(keep, :); n = size(P, 1);

isOp = false(n, 1); loopStart = false(n, 1); loopEnd = zeros(n, 1);
for i = 1:numel(serviceOps)
    a = map(serviceOps(i).pass_start_waypoint_index);
    b = map(serviceOps(i).pass_end_waypoint_index);
    isOp(a:b) = true; loopStart(a) = true; loopEnd(b) = serviceOps(i).plant_rect_index;
end

% fillet radii at transit corners (0 where the corner stays sharp)
d = diff(P, 1, 1); len = vecnorm(d, 2, 2); psiSeg = atan2(d(:,2), d(:,1));
R = zeros(n, 1); sharp = false(n, 1); sharp([1 n]) = true;
Rmin = 1 / cfg.lim.kappaMax;
for j = 2:n-1
    th = abs(wrapPi(psiSeg(j) - psiSeg(j-1)));
    if isOp(j)
        sharp(j) = loopStart(j) || loopEnd(j) > 0 || th > deg2rad(3);
        continue;
    end
    if th < deg2rad(3), continue; end
    Rj = f.filletRadius; ok = false;
    while Rj >= Rmin - 1e-9
        t = Rj * tan(th / 2);
        if th < deg2rad(150) && t <= 0.45 * min(len(j-1), len(j)) && ...
                filletClear(P(j-1,:), P(j,:), P(j+1,:), Rj, field) >= f.filletClearance
            ok = true; break;
        end
        Rj = Rj - 0.1;
    end
    if ok, R(j) = Rj; else, sharp(j) = th > cfg.hyb.turnExit; end
end

cut = find(sharp);
legs = struct('path', {}, 'dwell', {}, 'target', {}, 'isLoop', {});
for i = 1:numel(cut)-1
    a = cut(i); b = cut(i+1);
    path = polylineFilletPath(P(a:b, :), R(a:b), f.ds);
    isLoop = isOp(a) && isOp(b);
    if isLoop, vc = f.loopSpeed(robotId); else, vc = f.cruise(robotId); end
    path = speedProfile(cfg, path, vc, env, true);
    legs(end+1) = struct('path', path, 'dwell', cfg.hyb.dwell * loopStart(a), ...
        'target', loopEnd(b), 'isLoop', isLoop); %#ok<AGROW>
end
info.vertices = P; info.filletRadius = R; info.sharp = sharp; info.isOp = isOp;
info.length = sum(arrayfun(@(L) L.path.s(end), legs));
info.nTurns = numel(cut) - 1;
end

function c = filletClear(pPrev, pc, pNext, R, field)
% minimum distance [m] from the fillet arc to any plant rectangle
dIn = (pc - pPrev) / norm(pc - pPrev); dOut = (pNext - pc) / norm(pNext - pc);
th = wrapPi(atan2(dOut(2), dOut(1)) - atan2(dIn(2), dIn(1)));
t = R * tan(abs(th) / 2);
a0 = pc - t * dIn; psi0 = atan2(dIn(2), dIn(1)); k = sign(th) / R;
u = linspace(0, R*abs(th), 12).';
xy = [a0(1) + (sin(psi0 + k*u) - sin(psi0))/k, a0(2) - (cos(psi0 + k*u) - cos(psi0))/k];
c = min(rectClearance(xy, field.rectangles / field.m2px));
end
