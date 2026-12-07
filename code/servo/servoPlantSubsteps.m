function [X, sv, stats] = servoPlantSubsteps(X, sv, ref, kSched, bank, P, g, cfg)
%SERVOPLANTSUBSTEPS Advance the scheduled servo and the validation plant
% over one outer (MPC) period, i.e. cfg.nSub servo samples.
%   X      7-by-n plant states           sv   servo state struct with fields
%   ref    2-by-n [v_cmd; r_cmd]              I (integrators), uPrev (last
%   kSched 1-by-n commanded curvature         actuator command), rf (filtered
%   g      2-by-n terrain factors             reference)
%   stats  per-column fractions and errors accumulated over the period
% Gains are scheduled on (measured speed, commanded curvature) once per
% outer period; the reference is low-pass filtered, the integrator uses
% back-calculation anti-windup, and the actuator is rate- and
% magnitude-limited.
n = size(X, 2); dt = cfg.Ts; nSub = cfg.nSub;
[Kp, Ki, kff] = bankGains(bank, X(4,:), kSched);
aRef = dt / (cfg.servo.tauRef + dt);
kAw = 1 / cfg.servo.tauAw;
nz = cfg.unc.noiseStd;
sat = zeros(1, n); rl = zeros(1, n); se = zeros(2, n); uSum = zeros(2, n); ySum = zeros(2, n);
for j = 1:nSub
    sv.rf = sv.rf + aRef * (ref - sv.rf);
    meas = X(4:5,:) + nz .* randn(2, n);
    e = sv.rf - meas;
    uReq = kff .* sv.rf + Kp .* e + sv.I;
    [u, s1, r1] = actuatorLimit(uReq, sv.uPrev, cfg.plant, dt);
    sv.I = sv.I + dt * (Ki .* e + kAw * (u - uReq));
    sv.I = min(max(sv.I, -cfg.servo.intMax), cfg.servo.intMax);
    sv.uPrev = u;
    uSum = uSum + u; ySum = ySum + meas;
    X = plantStep(X, u, g, P, dt);
    sat = sat + s1; rl = rl + r1;
    se = se + (ref - X(4:5,:)).^2;
end
stats.satFrac = sat / nSub;
stats.rateFrac = rl / nSub;
stats.rmsErr = sqrt(se / nSub);
stats.uMean = uSum / nSub;            % applied actuator command, period mean
stats.yMean = ySum / nSub;            % measured [v; r], period mean
end
