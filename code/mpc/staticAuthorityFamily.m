function env = staticAuthorityFamily(cfg, scale)
%STATICAUTHORITYFAMILY Formula baseline organised like the certified
% envelope family: one static actuator-authority envelope per pair of
% traction and turning levels, evaluated at the gain-ratio thresholds of
% the levels.  Used with the same online selection as the certified family.
%   scale (default 1) multiplies every speed cap; scale < 1 gives a more
%   conservative formula family (trade-off study).
if nargin < 2, scale = 1; end
nL = numel(cfg.fam.softness); vMin = cfg.lim.vMin;
env = staticAuthorityEnvelope(cfg);
vCapFam = zeros(nL*nL, numel(env.kq)); kCapFam = zeros(nL*nL, numel(env.vq));
for lr = 0:nL-1
    for lv = 0:nL-1
        e = staticAuthorityEnvelope(cfg, [cfg.fam.etaMin(1, lv+1); cfg.fam.etaMin(2, lr+1)]);
        row = lv + nL*lr + 1;
        vCapFam(row, :) = max(vMin, scale * e.vCap);
        kCapFam(row, :) = kCapOf(env, vCapFam(row, :));
    end
end
env.vCap = vCapFam(1, :); env.kCap = kCapFam(1, :);
env.vCapFam = vCapFam; env.kCapFam = kCapFam; env.etaMin = cfg.fam.etaMin;
end
