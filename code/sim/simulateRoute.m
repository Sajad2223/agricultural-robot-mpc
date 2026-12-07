function out = simulateRoute(cfg, legs, ctrl, bank, P, terrain, map, opts)
%SIMULATEROUTE Closed-loop simulation of one robot along a list of legs
% with the hybrid path / stop / turn / dwell supervisor.
%
%   legs(i).path     path struct with vDes (see speedProfile)
%   legs(i).dwell    dwell time [s] before the leg starts (after turning)
%   legs(i).target   target id completed when the leg ends (0 = none)
%   ctrl.type        'mpc' or 'pp';  ctrl.env  envelope used by the controller
%   P                one plant-parameter sample (struct of scalars)
%   terrain          terrainField struct, or [] for homogeneous terrain P.g
%   opts.seed        noise seed;  opts.x0 initial [x y psi] (default: path start)
%   opts.maxTime     simulation time limit [s]
%   opts.metricStart metrics ignore path-mode samples before this arc length [m]
%   opts.kick        yaw-rate disturbance opposing every turn [rad/s]
%
% Modes: 1 path (controller issues speed-curvature commands), 2 stop,
% 3 turn in place, 4 dwell.  Stop/turn/dwell issue velocity/yaw-rate
% references directly and bypass the envelope.
if nargin < 8, opts = struct(); end
if ~isfield(opts, 'seed'), opts.seed = 1; end
if ~isfield(opts, 'maxTime'), opts.maxTime = 600; end
if ~isfield(opts, 'metricStart'), opts.metricStart = 0; end
rng(opts.seed);
T = cfg.Tmpc; lim = cfg.lim; hyb = cfg.hyb;
mp = ctrl.mp;
adaptive = isfield(ctrl, 'adaptive') && ctrl.adaptive;   % level selected online
hasFam = isfield(map, 'fam'); nLv = 1;
if hasFam, nLv = size(map.fam.etaMin, 2); end
if adaptive
    for i = 1:numel(legs), legs(i).path.level = zeros(size(legs(i).path.kappa)); end
    est = gainEstimator(cfg); sel = selectLevel(cfg, ctrl.env);
end
kick = 0;
if isfield(opts, 'kick'), kick = opts.kick; end
bias0 = P.bias;
if isfield(ctrl, 'oracle') && ctrl.oracle     % true-soil level along every leg
    for i = 1:numel(legs)
        legs(i).path = oracleLevel(cfg, legs(i).path, ctrl.envProfile, P, terrain);
    end
end
nMax = ceil(opts.maxTime / T);

p0 = legs(1).path;
if isfield(opts, 'x0') && ~isempty(opts.x0), pose0 = opts.x0(:);
else, pose0 = [p0.x(1); p0.y(1); p0.psi(1)]; end
X = [pose0; 0; 0; 0; 0];
sv = servoInit(1);

L = struct('t', zeros(nMax,1), 'x', zeros(nMax,1), 'y', zeros(nMax,1), 'psi', zeros(nMax,1), ...
    'v', zeros(nMax,1), 'r', zeros(nMax,1), 'vCmd', zeros(nMax,1), 'kCmd', zeros(nMax,1), ...
    'rCmd', zeros(nMax,1), 'ey', nan(nMax,1), 'epsi', nan(nMax,1), 'mode', zeros(nMax,1), ...
    'leg', zeros(nMax,1), 'satFrac', zeros(nMax,1), 'rateFrac', zeros(nMax,1), ...
    'margin', nan(nMax,1), 'projected', false(nMax,1), 'solveTime', zeros(nMax,1), ...
    'slackM', zeros(nMax,1), 'g', zeros(nMax,2), 'uAct', zeros(nMax,2), 'sPath', nan(nMax,1), ...
    'level', zeros(nMax,1), 'levelTrue', zeros(nMax,1), 'lcb', nan(nMax,2), 'estValid', false(nMax,2), ...
    'eta', nan(nMax,2));
targetDone = zeros(0, 2);

iLeg = 1; mode = 3;                       % start by aligning with the first leg
dwellLeft = legs(1).dwell; idx = 1;
mem = struct('vPrev', lim.vMin, 'kPrev', 0, 'V', [], 'K', []);
done = false; k = 0;
while k < nMax && ~done
    k = k + 1;
    path = legs(iLeg).path;
    pose = X(1:3) + cfg.unc.poseNoiseStd .* randn(3, 1);
    vCmd = 0; kCmd = 0; rCmd = 0; ey = NaN; epsi = NaN; info = [];
    switch mode
        case 1                                           % ---- path mode
            loc = locateOnPath(path, pose, idx); idx = loc.idx;
            ey = loc.ey; epsi = loc.epsi;
            ym = X(4:5) + cfg.unc.noiseStd .* randn(2, 1);
            if ym(1) > 0.10, loc.kappaA = ym(2) / ym(1); else, loc.kappaA = mem.kPrev; end
            loc.kappaA = min(max(loc.kappaA, -1.5*lim.kappaMax), 1.5*lim.kappaMax);
            if path.s(end) - path.s(idx) <= hyb.posTol
                mode = 2;                                % arrived: stop
                if legs(iLeg).target > 0
                    targetDone(end+1, :) = [legs(iLeg).target, k*T]; %#ok<AGROW>
                end
            else
                if adaptive                  % rebuild the profile ahead for the current level
                    path = adaptProfile(cfg, path, ctrl.envProfile, idx, sel.code);
                    legs(iLeg).path = path;
                end
                if strcmp(ctrl.type, 'mpc')
                    [cmd, mem, info] = mpcStep(cfg, mp, path, loc, mem, ctrl.env, ctrl.envProject);
                else
                    [cmd, mem, info] = purePursuitStep(cfg, path, loc, pose, mem, ctrl.env);
                end
                vCmd = cmd.v; kCmd = cmd.kappa; rCmd = vCmd * kCmd;
            end
        case 2                                           % ---- stop
            if abs(X(4)) < hyb.stopSpeed && abs(X(5)) < 0.05
                if iLeg >= numel(legs)
                    done = true;
                else
                    iLeg = iLeg + 1; idx = 1; mode = 3;
                    dwellLeft = legs(iLeg).dwell;
                end
            end
        case 3                                           % ---- turn in place
            dpsi = wrapPi(path.psi(1) - pose(3));
            if abs(dpsi) <= hyb.turnExit
                if dwellLeft > 0, mode = 4; else, mode = 1; end
                mem = struct('vPrev', lim.vMin, 'kPrev', 0, 'V', [], 'K', []);
            else
                rCmd = min(max(hyb.turnGain * dpsi, -hyb.turnRate), hyb.turnRate);
            end
        case 4                                           % ---- dwell
            dwellLeft = dwellLeft - T;
            if dwellLeft <= 0, mode = 1; end
    end

    if isempty(terrain), g = P.g; else, g = terrainGain(terrain, X(1), X(2)); end
    P.bias = bias0;
    if kick ~= 0 && mode == 1 && abs(path.kappa(idx)) >= 0.3
        P.bias = bias0 - sign(path.kappa(idx)) * kick;   % yaw disturbance opposing the turn
    end
    [X, sv, st] = servoPlantSubsteps(X, sv, [vCmd; rCmd], kCmd, bank, P, g, cfg);
    if mode == 1 && isfield(path, 'level')    % level behind the command just applied
        L.level(k) = path.level(idx);
    end
    if adaptive
        est = gainEstimator(cfg, est, st.yMean, st.uMean);
        sel = selectLevel(cfg, ctrl.env, sel, est);
        L.lcb(k,:) = est.lcb(:).'; L.estValid(k,:) = est.valid(:).';
    end
    if hasFam                                 % level of the true vehicle and soil here
        et = g(:) .* [P.aV; P.aR] ./ cfg.plant.gNom;      % true gain ratios here
        lt = levelFromEta(map.fam.etaMin, et);
        L.levelTrue(k) = lt(1) + nLv * lt(2); L.eta(k,:) = et.';
    end

    if isfinite(ey)                     % log the TRUE path-frame errors
        locT = locateOnPath(path, X(1:3), idx); ey = locT.ey; epsi = locT.epsi;
    end
    L.t(k) = k*T; L.x(k) = X(1); L.y(k) = X(2); L.psi(k) = X(3); L.v(k) = X(4); L.r(k) = X(5);
    L.vCmd(k) = vCmd; L.kCmd(k) = kCmd; L.rCmd(k) = rCmd; L.ey(k) = ey; L.epsi(k) = epsi;
    L.mode(k) = mode; L.leg(k) = iLeg; L.satFrac(k) = st.satFrac; L.rateFrac(k) = st.rateFrac;
    L.g(k,:) = g(:).'; L.uAct(k,:) = sv.uPrev(:).'; L.sPath(k) = path.s(idx);
    if ~isempty(info)
        L.projected(k) = info.projected; L.solveTime(k) = info.solveTime; L.slackM(k) = info.slackM;
        L.margin(k) = min(interpGrid(map.speedGrid, map.curvGrid, map.M, vCmd, kCmd), ...
                          interpGrid(map.speedGrid, map.curvGrid, map.M, vCmd, -kCmd));
    end
end
f = fieldnames(L);
for i = 1:numel(f), L.(f{i}) = L.(f{i})(1:k, :); end
out = struct('log', L, 'completed', done, 'targetDone', targetDone, 'name', ctrl.name);
out.metrics = runMetrics(cfg, L, done, map, opts.metricStart);
out.metrics.plannedPathTime = sum(arrayfun(@(g) sum(g.path.ds ./ max(g.path.vDes(1:end-1), 0.05)), legs));
end
