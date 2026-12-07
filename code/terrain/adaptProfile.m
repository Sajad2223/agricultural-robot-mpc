function path = adaptProfile(cfg, path, env, idx, code)
%ADAPTPROFILE Rebuild the desired speed just ahead of the vehicle for the
% level selected online.
%   The level `code` is trusted over cfg.est.dTrust metres ahead of sample
%   idx; beyond that the level-0 profile computed by speedProfile applies.
%   The window is extended by the braking distance, and the backward pass
%   starts from the level-0 backward-pass speed at its end, so the vehicle
%   can always return to the level-0 profile with the planned deceleration.
%   The forward pass starts from the desired speed just behind the vehicle.
lim = cfg.lim; n = numel(path.s); ds = path.ds;
i2 = min(n, idx + round(cfg.est.dTrust / ds));
i3 = min(n, i2 + path.nBrake);
k = idx:i2;
path.level(k) = code;
path.level(i2+1:i3) = 0;
v = path.vRaw(idx:i3);
cap = max(lim.vMin, min(path.vCruise, envCap(env, path.kappa(k), code)));
free = ~path.isCreep(k);
v(free) = cap(free);                         % indices 1..numel(k) of the window
v(end) = min(v(end), path.vBack(i3));
aDec = cfg.mpc.aDec; aAcc = lim.dvMax / cfg.Tmpc;
for i = numel(v)-1:-1:1
    v(i) = min(v(i), sqrt(v(i+1)^2 + 2*aDec*ds));
end
v(1) = min(v(1), sqrt(path.vDes(max(idx - 1, 1))^2 + 2*aAcc*ds));
for i = 2:numel(v)
    v(i) = min(v(i), sqrt(v(i-1)^2 + 2*aAcc*ds));
end
path.vDes(idx:i3) = v;
end
