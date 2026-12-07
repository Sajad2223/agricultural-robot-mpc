function env = familyCaps(cfg, env, thr0, thr)
%FAMILYCAPS Speed caps of an envelope family from its margin maps.
%   env.maps.full{l}, env.maps.tr{l}  margin maps of the full and
%   traction-only levels (see buildEnvelopeFamily); thr0 is the margin
%   threshold of level 0 and thr that of the levels above it (defaults:
%   cfg.mu.threshold and cfg.fam.threshold).
%   A speed certified for a class is certified for every class contained
%   in it, so the caps are made monotone: a level allows at least what the
%   level below allows, and a full level at least what its traction-only
%   level allows.  Row lv + nL*lr + 1 of env.vCapFam is the cap for
%   traction level lv and turning level lr (see envCap).
if nargin < 3, thr0 = cfg.mu.threshold; end
if nargin < 4, thr = cfg.fam.threshold; end
nL = numel(env.maps.full);
e0 = buildEnvelope(cfg, env.maps.full{1}, thr0);
nK = numel(e0.kq); full = zeros(nL, nK); tr = zeros(nL, nK);
full(1, :) = e0.vCap; tr(1, :) = e0.vCap;
for l = 1:nL-1
    e = buildEnvelope(cfg, env.maps.tr{l+1}, thr);
    tr(l+1, :) = max(e.vCap, tr(l, :));
    e = buildEnvelope(cfg, env.maps.full{l+1}, thr);
    full(l+1, :) = max([e.vCap; full(l, :); tr(l+1, :)], [], 1);
end
vCapFam = zeros(nL*nL, nK); kCapFam = zeros(nL*nL, numel(e0.vq));
for lr = 0:nL-1
    for lv = 0:nL-1
        row = lv + nL*lr + 1;
        vCapFam(row, :) = max(full(min(lv, lr) + 1, :), tr(lv + 1, :));
        kCapFam(row, :) = kCapOf(e0, vCapFam(row, :));
    end
end
f = fieldnames(e0);
for i = 1:numel(f), env.(f{i}) = e0.(f{i}); end       % level-0 envelope fields
env.vCapFam = vCapFam; env.kCapFam = kCapFam; env.vCapFull = full; env.vCapTr = tr;
env.thresholds = [thr0 thr];
end
