function tauS = identifyServoLag(cfg, bank)
%IDENTIFYSERVOLAG Effective first-order lag of the nominal closed servo
% loop from yaw-rate command to yaw rate (63 % rise time of a step at the
% centre of the grid, including the reference prefilter).  The MPC uses
% this single number as its model of the servo layer.
rngState = rng; rng(cfg.seed + 3);
P = pickTheta(sampleTheta(cfg, 1, 'nominal'), 1);
c2 = cfg; c2.unc.noiseStd = [0; 0]; c2.nSub = 1; c2.Tmpc = cfg.Ts;
v0 = 0.40; k0 = 0.4; k1 = 0.8;
X = zeros(7, 1); sv = servoInit(1);
for n = 1:round(6 / cfg.Ts)                      % settle at (v0, k0)
    [X, sv] = servoPlantSubsteps(X, sv, [v0; v0*k0], k0, bank, P, P.g, c2);
end
r0 = X(5); n63 = NaN; rEnd = NaN; rr = zeros(1, round(4 / cfg.Ts));
for n = 1:numel(rr)
    [X, sv] = servoPlantSubsteps(X, sv, [v0; v0*k1], k1, bank, P, P.g, c2);
    rr(n) = X(5);
end
rEnd = mean(rr(end-25:end));
n63 = find((rr - r0) >= 0.632 * (rEnd - r0), 1, 'first');
tauS = n63 * cfg.Ts;
rng(rngState);
end
