function fam = buildEnvelopeFamily(cfg, D)
%BUILDENVELOPEFAMILY Nested family of certified envelopes.
%   D is the level-0 design from expIdentification (frdData, models, bank,
%   map, env, val).  Two kinds of level are certified above level 0:
%     full level l          traction AND turning gain ratios at level l
%     traction-only level l traction at level l, turning anywhere in the
%                           identified family (turning not yet observed)
%   For each, the frequency-response campaign is repeated on that part of
%   the family (sampleThetaClass) and the margin map is recomputed with the
%   SAME servo bank.  familyCaps turns the maps into speed caps with the
%   thresholds cfg.mu.threshold (level 0) and cfg.fam.threshold (above).
%   Each level is then checked on the nonlinear model with fresh vehicles
%   of that level.
%
%   fam.env   envelope struct for the controllers (see familyCaps), with
%             etaMin (gain-ratio thresholds) and maps (margin maps)
%   fam.full, fam.tr   caps of the full and traction-only levels (nL rows)
%   fam.maps, fam.val  full margin maps and nonlinear validation per level
nL = numel(cfg.fam.softness);
maps.full = cell(1, nL); maps.tr = cell(1, nL); maps.full{1} = D.map; maps.tr{1} = D.map;
for l = 1:nL-1
    maps.tr{l+1} = computeMuMap(cfg, runFrdExperiments(cfg, [l 0]), D.bank, D.models);
    maps.full{l+1} = computeMuMap(cfg, runFrdExperiments(cfg, [l l]), D.bank, D.models);
end
slim = @(m) struct('speedGrid', m.speedGrid, 'curvGrid', m.curvGrid, 'M', m.M, 'conf', m.conf, ...
    'confMin', m.confMin, 'threshold', m.threshold);
env = struct('etaMin', cfg.fam.etaMin);
env.maps.full = cellfun(slim, maps.full, 'UniformOutput', false);
env.maps.tr = cellfun(slim, maps.tr, 'UniformOutput', false);
env = familyCaps(cfg, env);
full = env.vCapFull; tr = env.vCapTr;

val.full = cell(1, nL); val.tr = cell(1, nL);
if isfield(D, 'val'), val.full{1} = D.val; else, val.full{1} = validateEnvelope(cfg, D.bank, D.env); end
val.tr{1} = val.full{1};
for l = 1:nL-1
    eL = D.env; eL.vCap = full(l+1, :);
    val.full{l+1} = validateEnvelope(cfg, D.bank, eL, [l l]);
    eL.vCap = tr(l+1, :);
    val.tr{l+1} = validateEnvelope(cfg, D.bank, eL, [l 0]);
end
fam = struct('env', env, 'full', full, 'tr', tr, 'maps', maps, 'val', val, 'levels', 0:nL-1);
end
