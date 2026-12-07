function R = expFarm(cfg, D)
%EXPFARM Full-farm two-robot plant-row coverage: the controllers on the
% same routes, a nominal run plus paired uncertainty draws, and a
% comparison of the two target-allocation strategies.
%   D.map.fam (envelope family, see familyDesign) adds the oracle, the
%   online level selection and the static-formula family to the comparison.
fprintf('[7/8] Full-farm missions\n');
field = loadField(cfg); bank = D.bank; map = D.map; tauS = D.tauS;
vT = min(cfg.farm.cruise, D.env.vCap(1));
plan = planMission(cfg, field, vT, 'minmax');
planNear = planMission(cfg, field, vT, 'nearest');
routes = buildMissionRoutes(cfg, field, plan);
routesNear = buildMissionRoutes(cfg, field, planNear);
names = {'pp', 'mpc', 'mpc_mu'};
if isfield(map, 'fam'), names = [names, {'mpc_or', 'mpc_ad', 'mpc_fxad'}]; end
nC = numel(names);
nM = cfg.exp.farmDraws; nS = cfg.exp.farmSoftDraws; nD = 1 + nM + nS;
bbox = [0, size(field.image, 2), 0, size(field.image, 1)] / field.m2px;

% draw 1: nominal plant; next nM: mixed soil; last nS: homogeneous soft soil
draws = cell(nD, 1); soil = strings(nD, 1);
Pn = pickTheta(sampleTheta(cfg, 1, 'nominal'), 1);
draws{1} = struct('P', {{Pn, Pn}}, 'terrain', [], 'seed', cfg.seed + 9000); soil(1) = "nominal";
for k = 2:nD
    rng(cfg.seed + 2000 + k);
    Pk = sampleTheta(cfg, 2, 'random');
    if k <= 1 + nM, T = terrainField(cfg, bbox, 30); soil(k) = "mixed";
    else, T = softTerrain(cfg); soil(k) = "soft"; end
    draws{k} = struct('P', {{pickTheta(Pk, 1), pickTheta(Pk, 2)}}, 'terrain', T, ...
        'seed', cfg.seed + 9000 + k);
end
keep = false(nD, 1); keep([1, 2, 2 + nM]) = true;        % logs kept for three runs

% Serial on purpose: this loop deadlocked under parfor (idle workers), and
% one mission takes only a few seconds.
res = cell(nD, nC); tFarm = tic;
for j = 1:nD * nC
    [k, c] = ind2sub([nD, nC], j);
    ctrl = makeController(cfg, names{c}, map, tauS);
    res{j} = simulateMission(cfg, field, routes, ctrl, bank, map, draws{k}, keep(k));
    if mod(j, nD) == 0
        fprintf('  farm missions: %s done (%d of %d, %.0f s)\n', names{c}, j, nD * nC, toc(tFarm));
    end
end
ctrlMu = makeController(cfg, 'mpc_mu', map, tauS);
resNear = simulateMission(cfg, field, routesNear, ctrlMu, bank, map, draws{1}, true);

R = struct('names', {names}, 'res', {res}, 'plan', plan, 'planNear', planNear, ...
    'routes', routes, 'routesNear', routesNear, 'resNear', resNear, 'draws', {draws}, ...
    'soil', soil, 'keep', keep);
saveStruct(fullfile(cfg.paths.data, 'farm.mat'), R, '-v7.3');
end
