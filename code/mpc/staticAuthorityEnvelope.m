function env = staticAuthorityEnvelope(cfg, eta)
%STATICAUTHORITYENVELOPE Formula baseline: largest speed at each curvature
% for which the steady-state actuator commands of the WORST vehicle stay
% inside their limits (manuscript Eq. (yaw_effort) and its speed analogue),
% intersected with the static limits.  No dynamics, no tracking
% specification, no headroom for corrections.
%   eta  low-frequency gain ratios [traction; turning] assumed for the
%        vehicle (default: the minimum of the identified family)
if nargin < 2, eta = cfg.fam.etaMin(:, 1); end
p = cfg.plant; u = cfg.unc; lim = cfg.lim;
env = staticEnvelope(cfg, 1);
tauR = p.tauR * u.tauScale(2); crv = p.crv * u.couplingScale(2);
tauV = p.tauV * u.tauScale(2); cvr = p.cvr * u.couplingScale(2);
gain = eta(:) .* p.gNom .* [p.Kv; p.Kr];          % lumped static gains
vv = linspace(0, lim.vMax, 1401);
vCap = env.vCap;
for q = 1:numel(env.kq)
    k = env.kq(q);
    ok = (1 + tauR*crv*vv) .* vv * k <= p.uMax(2) * gain(2) + 1e-12 & ...
         vv .* (1 + tauV*cvr*vv*k) <= p.uMax(1) * gain(1) + 1e-12;
    vAuth = vv(max(1, nnz(cumprod(double(ok)) > 0)));
    vCap(q) = max(lim.vMin, min(vCap(q), vAuth));
end
vCap = cummin(vCap);
env.vCap = vCap; env.kCap = kCapOf(env, vCap);
end
