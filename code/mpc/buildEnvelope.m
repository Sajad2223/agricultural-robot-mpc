function env = buildEnvelope(cfg, map, threshold)
%BUILDENVELOPE Certified speed-curvature envelope from the margin map.
%   env.vCap(|kappa|)   largest speed v such that every speed in
%                       [vMin, v] has margin >= threshold at that curvature
%   env.kCap(v)         largest |kappa| certified at speed v
% The margin and confidence tables are interpolated bilinearly.
if nargin < 3, threshold = map.threshold; end
lim = cfg.lim;
kq = linspace(0, lim.kappaMax, 97);
vq = linspace(lim.vMin, lim.vMax, 111);
[VV, KK] = ndgrid(vq, kq);
Mq = min(interpGrid(map.speedGrid, map.curvGrid, map.M, VV, KK), ...
         interpGrid(map.speedGrid, map.curvGrid, map.M, VV, -KK));
Cq = min(interpGrid(map.speedGrid, map.curvGrid, map.conf, VV, KK), ...
         interpGrid(map.speedGrid, map.curvGrid, map.conf, VV, -KK));
ok = Mq >= threshold & Cq >= map.confMin;
okRun = cumprod(double(ok), 1) > 0;                % certified from vMin upward
nOk = sum(okRun, 1);
vCap = nan(size(kq));
vCap(nOk > 0) = vq(nOk(nOk > 0));
% make the cap non-increasing in |kappa| (inner approximation, convex use)
vCap(isnan(vCap)) = lim.vMin;
vCap = cummin(vCap);
kCap = zeros(size(vq));
for a = 1:numel(vq)
    idx = find(vCap >= vq(a) - 1e-12, 1, 'last');
    if ~isempty(idx), kCap(a) = kq(idx); end
end
env = struct('kq', kq, 'vq', vq, 'vCap', vCap, 'kCap', kCap, ...
    'threshold', threshold, 'emptyAtVmin', nOk == 0, 'Mq', Mq);
end
