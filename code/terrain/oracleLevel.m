function path = oracleLevel(cfg, path, env, P, terrain)
%ORACLELEVEL Envelope-family level along a path from the TRUE soil and
% vehicle (upper bound on what any online selection rule can achieve).
%   The level of each channel at a path sample is the largest one whose
%   gain-ratio threshold is met everywhere within cfg.fam.erode metres of
%   it; the desired speed profile is then recomputed with that level.
n = numel(path.s); eta = zeros(2, n); a = [P.aV; P.aR];
for i = 1:n
    if isempty(terrain), g = P.g; else, g = terrainGain(terrain, path.x(i), path.y(i)); end
    eta(:, i) = g(:) .* a ./ cfg.plant.gNom;
end
lv = levelFromEta(env.etaMin, eta);
w = max(1, round(cfg.fam.erode / path.ds));
lv = [movmin(lv(1, :), 2*w + 1); movmin(lv(2, :), 2*w + 1)];
path.level = reshape(lv(1, :) + size(env.etaMin, 2) * lv(2, :), size(path.kappa));
path = speedProfile(cfg, path, path.vCruise, env, path.stopAtEnd);
end
