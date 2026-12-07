function plan = planMission(cfg, field, vTransit, strategy)
%PLANMISSION Assign plant-row targets to the two robots and order them.
%   vTransit  1x2 transit speeds used for time estimates [m/s]
%   strategy  'minmax'  heterogeneity-aware: minimise the estimated
%                       makespan (largest robot completion time) by local
%                       search over assignment and visiting order
%             'nearest' baseline: each target goes to the robot whose start
%                       is closest on the graph, visited nearest-first
% Targets are plant-row rectangles; each is entered through its access
% node (a corner node of the rectangle).
if nargin < 4, strategy = 'minmax'; end
f = cfg.farm; G = field.G;
nodes = f.objectiveNodes(:).'; nT = numel(nodes); starts = f.startNodes;

% fixed node -> rectangle map (independent of visiting order)
rectOf = zeros(1, nT); used = [];
R = field.rectangles;
for i = 1:nT
    p = field.points(nodes(i), :);
    dx = max([R(:,1) - p(1), zeros(size(R,1),1), p(1) - (R(:,1) + R(:,3))], [], 2);
    dy = max([R(:,2) - p(2), zeros(size(R,1),1), p(2) - (R(:,2) + R(:,4))], [], 2);
    ctr = [R(:,1) + R(:,3)/2, R(:,2) + R(:,4)/2];
    score = hypot(dx, dy) + 0.005 * vecnorm(ctr - p, 2, 2);
    score(used) = inf;
    [~, rectOf(i)] = min(score); used(end+1) = rectOf(i); %#ok<AGROW>
end

% time model: transit time on the lane graph + per-target service time
Dtt = distances(G, nodes, nodes);                  % target-target [m]
Dst = distances(G, starts, nodes);                 % start-target  [m]
rect = R(rectOf, :) / field.m2px;
loopLen = 2*(rect(:,4) + 2*f.headClearance) + 2*(rect(:,3) + 2*f.laneClearance);
tTurn = (pi/2) / cfg.hyb.turnRate + 2.0;           % one stop-and-turn event [s]
service = zeros(2, nT);
for q = 1:2
    service(q,:) = loopLen.' / f.loopSpeed(q) + 6*tTurn + cfg.hyb.dwell;
end
cost = @(q, seq) seqTime(q, seq, Dst, Dtt, service, vTransit);

% baseline: nearest robot (graph distance), nearest-neighbour order
[~, owner] = min(Dst, [], 1);
seq = cell(1, 2);
for q = 1:2
    rem = find(owner == q); cur = 0; s = [];
    while ~isempty(rem)
        if cur == 0, dd = Dst(q, rem); else, dd = Dtt(cur, rem); end
        [~, j] = min(dd); cur = rem(j); s(end+1) = cur; rem(j) = []; %#ok<AGROW>
    end
    seq{q} = s;
end

if strcmp(strategy, 'minmax')
    best = [max(cost(1, seq{1}), cost(2, seq{2})), cost(1, seq{1}) + cost(2, seq{2})];
    improved = true;
    while improved
        improved = false;
        cand = neighbours(seq);
        for c = 1:numel(cand)
            sc = cand{c};
            val = [max(cost(1, sc{1}), cost(2, sc{2})), cost(1, sc{1}) + cost(2, sc{2})];
            if val(1) < best(1) - 1e-6 || (abs(val(1) - best(1)) <= 1e-6 && val(2) < best(2) - 1e-6)
                best = val; seq = sc; improved = true; break;
            end
        end
    end
end

plan.strategy = strategy; plan.rectOfNode = containers.Map('KeyType', 'double', 'ValueType', 'double');
for i = 1:nT, plan.rectOfNode(nodes(i)) = rectOf(i); end
plan.targetRects = rectOf;
for q = 1:2
    tn = nodes(seq{q}); route = starts(q); cur = starts(q);
    for i = 1:numel(tn)
        pth = shortestpath(G, cur, tn(i));
        route = [route, pth(2:end)]; cur = tn(i); %#ok<AGROW>
    end
    plan.robot(q).targetNodes = tn;
    plan.robot(q).targetRects = rectOf(seq{q});
    plan.robot(q).nodes = route;
    plan.robot(q).estTime = cost(q, seq{q});
end
plan.makespanEst = max([plan.robot.estTime]);
end

function t = seqTime(q, seq, Dst, Dtt, service, v)
if isempty(seq), t = 0; return; end
d = Dst(q, seq(1));
for i = 2:numel(seq), d = d + Dtt(seq(i-1), seq(i)); end
t = d / v(q) + sum(service(q, seq));
end

function cand = neighbours(seq)
% relocate one target (same or other robot), swap two targets, 2-opt reversal
cand = {};
for q = 1:2
    o = 3 - q;
    for i = 1:numel(seq{q})
        t = seq{q}(i); rest = seq{q}; rest(i) = [];
        for p = 0:numel(seq{o})                      % move to the other robot
            sc = seq; sc{q} = rest; sc{o} = [seq{o}(1:p), t, seq{o}(p+1:end)];
            cand{end+1} = sc; %#ok<AGROW>
        end
        for p = 0:numel(rest)                        % move within the same robot
            if p == i - 1, continue; end
            sc = seq; sc{q} = [rest(1:p), t, rest(p+1:end)];
            cand{end+1} = sc; %#ok<AGROW>
        end
    end
    for i = 1:numel(seq{q})-1                        % 2-opt
        for j = i+1:numel(seq{q})
            sc = seq; sc{q}(i:j) = seq{q}(j:-1:i);
            cand{end+1} = sc; %#ok<AGROW>
        end
    end
end
for i = 1:numel(seq{1})                              % swap across robots
    for j = 1:numel(seq{2})
        sc = seq; sc{1}(i) = seq{2}(j); sc{2}(j) = seq{1}(i);
        cand{end+1} = sc; %#ok<AGROW>
    end
end
end
