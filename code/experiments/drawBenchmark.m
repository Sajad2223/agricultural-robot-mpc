function d = drawBenchmark(cfg, B, k, soil)
%DRAWBENCHMARK Paired uncertainty draw k for the benchmark maneuvers: one
% plant from Theta, one soil field per maneuver, an initial pose offset
% and a cruise profile (slow or fast robot).  Deterministic in (k, soil).
%   soil = 'mixed'  random firm base with soft patches
%          'soft'   homogeneous soil at the soft end of the identified range
%          'outside' homogeneous soil softer than the identified range
%          'firm'   homogeneous soil at the firm end of the identified range
%          'gradient' softness varying linearly across the maneuver (slope
%                   cfg.exp.gradSlope, inside the slope bound of selectLevel)
%          'step'   firm soil with an abrupt fully soft region over the curved
%                   part of the maneuver (breaks the slope bound)
%          'scatter' mixed soil whose turning factor follows an independent field
%   Appending '+kick' (e.g. 'soft+kick') adds a yaw-rate disturbance that
%   opposes every turn (cfg.exp.kickRate), see simulateRoute.
if nargin < 4, soil = 'mixed'; end
d.kick = cfg.exp.kickRate * contains(soil, '+kick');
soil = strtok(soil, '+');
rng(cfg.seed + 1000 + k);
d.P = pickTheta(sampleTheta(cfg, 1, 'random'), 1);
d.cruise = cfg.farm.cruise(1 + mod(k, 2));
d.offset = 0.10 * (2*rand - 1);
d.headErr = deg2rad(5) * (2*rand - 1);
for b = 1:numel(B)
    p = B(b).path;
    bbox = [min(p.x) - 1, max(p.x) + 1, min(p.y) - 1, max(p.y) + 1];
    d.terrain{b} = terrainField(cfg, bbox, 2 + randi(3));
    if strcmp(soil, 'soft'), d.terrain{b} = softTerrain(cfg); end
    if strcmp(soil, 'outside'), d.terrain{b} = softTerrain(cfg, cfg.exp.outsideDrop); end
    if strcmp(soil, 'firm'), d.terrain{b} = softTerrain(cfg); d.terrain{b}.sBase = 0; end
    if strcmp(soil, 'gradient')
        T = softTerrain(cfg); T.sBase = 0.15 + 0.5*rand; ang = 2*pi*rand;
        T.grad = cfg.exp.gradSlope * [cos(ang) sin(ang)]; T.c0 = [mean(bbox(1:2)) mean(bbox(3:4))];
        d.terrain{b} = T;
    end
    if strcmp(soil, 'step')
        T = softTerrain(cfg); T.sBase = 0; cv = abs(p.kappa) >= 0.3;
        T.box = [min(p.x(cv)) - 0.3, max(p.x(cv)) + 0.3, min(p.y(cv)) - 0.3, max(p.y(cv)) + 0.3];
        d.terrain{b} = T;
    end
    if strcmp(soil, 'scatter'), d.terrain{b}.turn = terrainField(cfg, bbox, 2 + randi(3)); end
end
d.seed = cfg.seed + 5000 + k;
end
