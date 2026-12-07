function test_smoke()
%TEST_SMOKE Fast end-to-end checks of the pipeline (well under a minute
% once results/fast/data/identification.mat exists).
%   matlab -batch "cd code; addpath(genpath(pwd)); test_smoke"
% Every check is an assert; the function returns silently on success.
here = fileparts(mfilename('fullpath'));
addpath(genpath(fileparts(here)));
cfg = covConfig('fast');
idFile = fullfile(cfg.paths.data, 'identification.mat');
if exist(idFile, 'file'), D = load(idFile); else, D = expIdentification(cfg); end
lim = cfg.lim; tol = 1e-9;

% 1. certified envelope: within static limits and non-increasing in |kappa|
env = buildEnvelope(cfg, D.map);
assert(all(diff(env.vCap) <= tol), 'vCap must be non-increasing in |kappa|.');
assert(all(env.vCap >= lim.vMin - tol & env.vCap <= lim.vMax + tol), 'vCap outside speed limits.');
assert(D.val.violInsideCertified <= 0.05, 'Envelope check: violations inside the certified set.');
fprintf('envelope        ok   (vCap(0) = %.2f m/s, %d of %d grid points certified)\n', ...
    env.vCap(1), nnz(D.map.safe), numel(D.map.safe));

% 2. projection always lands inside the envelope and the static limits
rng(1);
for i = 1:500
    v = 1.2 * rand; k = 3 * (rand - 0.5);
    [vP, kP] = projectCommand(cfg, env, v, k);
    cap = interp1(env.kq, env.vCap, min(abs(kP), env.kq(end)));
    assert(vP <= max(cap, lim.vMin) + tol && vP >= lim.vMin - tol, 'Projected speed not admissible.');
    assert(abs(kP) <= lim.kappaMax + tol, 'Projected curvature not admissible.');
end
fprintf('projection      ok\n');

% 3. one MPC update: QP solves, bounds and per-update rate limits hold
ctrl = makeController(cfg, 'mpc_mu', D.map, D.tauS);
path = pathFromPrimitives([0 0], 0, [6 0; pi 1; 6 0], cfg.farm.ds);
path = speedProfile(cfg, path, cfg.farm.cruise(2), ctrl.env, true);
mem = struct('vPrev', lim.vMin, 'kPrev', 0, 'V', [], 'K', []);
loc = struct('idx', 1, 'ey', 0.08, 'epsi', deg2rad(4), 'kappaA', 0);
[cmd, ~, info] = mpcStep(cfg, ctrl.mp, path, loc, mem, ctrl.env);
assert(info.ok, 'QP did not solve.');
assert(abs(cmd.v - mem.vPrev) <= lim.dvMax + 1e-6 && abs(cmd.kappa - mem.kPrev) <= lim.dkMax + 1e-6, ...
    'Rate limits violated.');
assert(cmd.v >= lim.vMin - tol && cmd.v <= lim.vMax + tol && abs(cmd.kappa) <= lim.kappaMax + tol, ...
    'Static limits violated.');
fprintf('mpc step        ok   (%.1f ms)\n', 1e3 * info.solveTime);

% 4. closed loop on the U-turn, nominal plant: completes, stays in the
%    corridor, and the margin-aware controller never leaves the certified set
P = pickTheta(sampleTheta(cfg, 1, 'nominal'), 1);
names = {'pp', 'mpc', 'mpc_mu'};
for c = 1:numel(names)
    ctrl = makeController(cfg, names{c}, D.map, D.tauS);
    p = speedProfile(cfg, pathFromPrimitives([0 0], 0, [6 0; pi 1; 6 0], cfg.farm.ds), ...
        cfg.farm.cruise(2), ctrl.env, true);
    legs = struct('path', p, 'dwell', 0, 'target', 0, 'isLoop', false);
    out = simulateRoute(cfg, legs, ctrl, D.bank, P, [], D.map, struct('seed', 7, 'maxTime', 240));
    m = out.metrics;
    assert(out.completed, '%s did not finish the U-turn.', names{c});
    assert(m.maxEy < cfg.mpc.eyMax, '%s left the tracking corridor.', names{c});
    if strcmp(names{c}, 'mpc_mu')
        assert(m.outsideCertFrac == 0, 'Margin-aware MPC issued a command outside the certified set.');
    end
    fprintf('u-turn %-8s ok   (max |e_y| = %.3f m, %.1f s)\n', names{c}, m.maxEy, m.time);
end

% 5. mission planning: every target assigned exactly once, routes exist
field = loadField(cfg);
assert(size(field.points, 1) == 480 && size(field.rectangles, 1) == 120, 'Unexpected field size.');
plan = planMission(cfg, field, cfg.farm.cruise, 'minmax');
assigned = [plan.robot(1).targetRects, plan.robot(2).targetRects];
assert(numel(assigned) == numel(cfg.farm.objectiveNodes) && numel(unique(assigned)) == numel(assigned), ...
    'Targets must be assigned exactly once.');
planNear = planMission(cfg, field, cfg.farm.cruise, 'nearest');
assert(plan.makespanEst <= planNear.makespanEst + 1e-6, 'Min-max plan worse than the nearest-robot plan.');
routes = buildMissionRoutes(cfg, field, plan);
assert(numel(routes(1).ops) + numel(routes(2).ops) == numel(assigned), 'Route misses a target loop.');
fprintf('mission plan    ok   (%d + %d targets, est. makespan %.1f min)\n', ...
    numel(plan.robot(1).targetRects), numel(plan.robot(2).targetRects), plan.makespanEst / 60);

% 6. envelope family (needs results/fast/data/family.mat from familyDesign):
%    monotone in the level and in |kappa|, level 0 unchanged; the oracle
%    never exceeds the cap of the true level; the online selection earns a
%    higher level on firm soil without leaving the true-soil envelope
famFile = fullfile(cfg.paths.data, 'family.mat');
if exist(famFile, 'file')
    fam = load(famFile); e = fam.env; nL = size(e.etaMin, 2);
    assert(all(all(diff(fam.full, 1, 1) >= -tol)) && all(all(diff(fam.tr, 1, 1) >= -tol)), ...
        'Family caps must not decrease with the level.');
    assert(all(all(fam.full >= fam.tr - tol)), 'A full level must allow at least its traction-only level.');
    assert(all(all(diff(e.vCapFam, 1, 2) <= tol)), 'Family caps must not increase with |kappa|.');
    assert(max(abs(e.vCapFam(1, :) - e.vCap)) <= tol, 'Level 0 must equal the single envelope.');
    assert(max(abs(envCap(e, e.kq, 0) - envCap(e, e.kq))) <= tol, 'envCap level 0 mismatch.');
    assert(isequal(levelFromEta(e.etaMin, [e.etaMin, [0; 0]]), repmat([0:nL-1, 0], 2, 1)), ...
        'levelFromEta does not recover the thresholds.');
    M = D.map; M.fam = e;
    Pf = pickTheta(sampleTheta(cfg, 1, 'nominal'), 1); Pf.g = [cfg.unc.gV(2); cfg.unc.gR(2)];
    lt = levelFromEta(e.etaMin, Pf.g .* [Pf.aV; Pf.aR] ./ cfg.plant.gNom); codeT = lt(1) + nL * lt(2);
    names = {'mpc_or', 'mpc_ad'};
    for c = 1:2
        ctrl = makeController(cfg, names{c}, M, D.tauS);
        p = speedProfile(cfg, pathFromPrimitives([0 0], 0, [6 0; pi 1; 6 0], cfg.farm.ds), ...
            cfg.farm.cruise(2), ctrl.env, true);
        legs = struct('path', p, 'dwell', 0, 'target', 0, 'isLoop', false);
        out = simulateRoute(cfg, legs, ctrl, D.bank, Pf, [], M, struct('seed', 7, 'maxTime', 240));
        L = out.log; pm = L.mode == 1; m = out.metrics;
        assert(out.completed && m.maxEy < cfg.mpc.eyMax, '%s run failed.', names{c});
        assert(all(L.vCmd(pm) <= envCap(e, L.kCmd(pm), codeT) + 1e-6) && m.outsideTrueFrac == 0, ...
            '%s exceeded the cap of the true level.', names{c});
        assert(m.raisedFrac > 0.3, '%s did not use a level above 0 on firm soil.', names{c});
        if strcmp(names{c}, 'mpc_ad')
            assert(m.levelAboveFrac == 0 && m.boundAboveFrac == 0, 'A level or a bound exceeded the true value on firm soil.');
        end
        fprintf('family %-8s ok   (max |e_y| = %.3f m, %.1f s, raised %.0f%% of the time)\n', ...
            names{c}, m.maxEy, m.time, 100 * m.raisedFrac);
    end
else
    fprintf('envelope family skipped (run familyDesign to create %s)\n', famFile);
end

fprintf('All smoke tests passed.\n');
end
