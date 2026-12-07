function val = validateEnvelope(cfg, bank, env, level)
%VALIDATEENVELOPE Empirical check of the certified envelope on the
% nonlinear validation plant (independent of the mu computation).
%
% For every (v, kappa) on a fine grid and every sampled plant, the servo is
% ramped to the constant command (v, v*kappa) at the MPC rate limits, held,
% and then perturbed by curvature-correction steps of size dKappa.  A plant
% "violates" at that operating point when an actuator is saturated in
% magnitude for more than 5 % of the evaluation window, or when the steady
% realized-curvature error exceeds the low-frequency bound
% A*(|kappa| + kappaFloor).
%   validateEnvelope(cfg, bank, env, level) draws the plants from one level
%   of the envelope family (default 0: the whole family).
if nargin < 4, level = 0; end
if isscalar(level), level = [level level]; end
rngState = rng; rng(cfg.seed + 2 + 10*level(1) + 5*(level(2) ~= level(1)));
vq = cfg.lim.vMin:0.05:cfg.lim.vMax + 1e-9;
kq = 0:0.1:cfg.lim.kappaMax + 1e-9;
nS = cfg.exp.envSamples; W = cfg.muw;
P = sampleThetaClass(cfg, nS, 'design', level);
tRamp = 2.0; tHold = 5.0; tPert = 4.0;
nRamp = round(tRamp/cfg.Tmpc); nHold = round(tHold/cfg.Tmpc); nPert = round(tPert/cfg.Tmpc);
viol = zeros(numel(vq), numel(kq)); satRate = viol; errRel = viol; errWorst = viol;
for a = 1:numel(vq)
    for b = 1:numel(kq)
        v0 = vq(a); k0 = kq(b);
        X = zeros(7, nS); sv = servoInit(nS);
        satHold = zeros(1, nS); eSum = zeros(1, nS); eAbs = zeros(1, nS); cnt = 0; nWin = 0;
        for k = 1:(nRamp + nHold + nPert)
            frac = min(1, k / nRamp);
            kc = k0;
            if k > nRamp + nHold       % square-wave curvature corrections
                kc = k0 + W.dKappa * sign(sin(2*pi*(k - nRamp - nHold)*cfg.Tmpc / 2.0));
            end
            ref = repmat([v0*frac; v0*frac*kc], 1, nS);
            [X, sv, st] = servoPlantSubsteps(X, sv, ref, kc*ones(1,nS), bank, P, P.g, cfg);
            if k > nRamp + round(0.5*nHold)
                satHold = satHold + st.satFrac; nWin = nWin + 1;
                % realized-curvature error (e_r - kappa e_v)/v relative to spec
                ek = ((ref(2,:) - X(5,:)) - kc*(ref(1,:) - X(4,:))) / v0;
                if k <= nRamp + nHold
                    eSum = eSum + ek; cnt = cnt + 1;
                end
                eAbs = max(eAbs, abs(ek));
            end
        end
        eSteady = abs(eSum / cnt) / (abs(k0) + W.kappaFloor);
        satHold = satHold / nWin;
        bad = satHold > 0.05 | eSteady > W.A;
        viol(a,b) = mean(bad); satRate(a,b) = mean(satHold > 0.05);
        errRel(a,b) = max(eSteady); errWorst(a,b) = max(eAbs) / (abs(k0) + W.kappaFloor);
    end
end
val = struct('vq', vq, 'kq', kq, 'violationFraction', viol, 'saturationFraction', satRate, ...
    'steadyRelError', errRel, 'peakRelError', errWorst, 'nSamples', nS);
% agreement with the certificate
[KK, VV] = meshgrid(kq, vq);
certified = VV <= interp1(env.kq, env.vCap, min(KK, env.kq(end))) + 1e-9;
val.certified = certified;
val.violInsideCertified = max(viol(certified));
val.fracOutsideViolating = mean(viol(~certified) > 0);
rng(rngState);
end
