function bank = designServoBank(cfg, models)
%DESIGNSERVOBANK SIMC-tuned PI gains with static feedforward at every grid
% point (Skogestad's half rule on the identified two-pole models).
%   u = kff.*ref + Kp.*e + integral(Ki.*e)
tauEff = models.tau1 + models.tau2/2;
theta = models.tau2/2 + cfg.Ts/2;              % neglected lag + zero-order hold
tc = cfg.servo.tauC;
Kp = tauEff ./ (abs(models.K) .* (tc + theta));
Ti = min(tauEff, 4*(tc + theta));
bank = struct('speedGrid', models.speedGrid, 'curvGrid', models.curvGrid, ...
    'Kp', Kp, 'Ki', Kp ./ Ti, 'kff', 1 ./ models.K);
end
