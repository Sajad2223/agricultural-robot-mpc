function env = staticEnvelope(cfg, scale)
%STATICENVELOPE Envelope implied by the static limits only (nominal MPC):
% v <= scale*vMax and |v*kappa| <= scale*rMax.  scale < 1 gives the
% uniformly tightened baseline family.
if nargin < 2, scale = 1; end
lim = cfg.lim;
kq = linspace(0, lim.kappaMax, 97);
vq = linspace(lim.vMin, lim.vMax, 111);
vCap = max(lim.vMin, min(scale*lim.vMax, scale*lim.rMax ./ max(kq, 1e-9)));
kCap = min(lim.kappaMax, scale*lim.rMax ./ vq);
kCap(vq > scale*lim.vMax + 1e-12) = 0;
env = struct('kq', kq, 'vq', vq, 'vCap', vCap, 'kCap', kCap, ...
    'threshold', NaN, 'emptyAtVmin', false(size(kq)), 'Mq', []);
end
