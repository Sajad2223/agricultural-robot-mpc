function res = simulateMission(cfg, field, routes, ctrl, bank, map, draw, keepLogs)
%SIMULATEMISSION Two-robot plant-row coverage mission with one controller.
%   routes  from buildMissionRoutes;  draw.P{q} plant sample of robot q,
%   draw.terrain terrain field ([] = homogeneous), draw.seed noise seed
% Returns per-robot metrics, target completion times, the coverage-cost
% curve H(t), crop clearances and the minimum inter-robot distance.
if nargin < 8, keepLogs = false; end
rects = field.rectangles / field.m2px;
ev = zeros(0, 3);
for q = 1:2
    legs = routeToLegs(cfg, field, routes(q).xyPx, routes(q).ops, q, ctrl.envProfile);
    out = simulateRoute(cfg, legs, ctrl, bank, draw.P{q}, draw.terrain, map, ...
        struct('seed', draw.seed + 17*q, 'maxTime', 3*3600));
    m = out.metrics; L = out.log;
    [cl, inside] = rectClearance([L.x, L.y], rects);
    m.minClearance = min(cl); m.plantHits = nnz(inside);
    m.nTargets = size(out.targetDone, 1); m.nAssigned = nnz([legs.target] > 0);
    m.stopTurnTime = sum(L.mode ~= 1) * cfg.Tmpc;
    res.robot(q).metrics = m;
    res.robot(q).targetDone = out.targetDone;
    if keepLogs, res.robot(q).log = L; res.robot(q).legs = legs; end
    traj{q} = [L.t, L.x, L.y]; %#ok<AGROW>
    ev = [ev; out.targetDone, q*ones(size(out.targetDone, 1), 1)]; %#ok<AGROW>
end
% coverage cost: remaining target area [m^2]
area = rects(ev(:,1), 3) .* rects(ev(:,1), 4);
[tSort, order] = sort(ev(:,2));
res.coverage.t = [0; tSort];
ids = [routes(1).ops.plant_rect_index, routes(2).ops.plant_rect_index];
allArea = sum(rects(ids, 3) .* rects(ids, 4));
res.coverage.H = allArea - [0; cumsum(area(order))];
res.coverage.total = allArea;
nAssigned = numel(routes(1).ops) + numel(routes(2).ops);
if size(ev, 1) == nAssigned, res.Tcov = max(ev(:,2)); else, res.Tcov = inf; end
res.missionTime = [res.robot(1).metrics.time, res.robot(2).metrics.time];
res.events = ev;
% minimum inter-robot distance on a common time grid (parked after finishing)
n = max(size(traj{1}, 1), size(traj{2}, 1));
pad = @(A) [A; repmat(A(end,:), n - size(A, 1), 1)];
A = pad(traj{1}); B = pad(traj{2});
res.minRobotDistance = min(hypot(A(:,2) - B(:,2), A(:,3) - B(:,3)));
res.name = ctrl.name;
end
