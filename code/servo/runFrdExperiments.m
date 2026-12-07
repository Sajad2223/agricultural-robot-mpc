function frdData = runFrdExperiments(cfg, level)
%RUNFRDEXPERIMENTS Multisine frequency-response experiments on the
% validation plant over the speed-curvature grid.
%
% At every grid point the robot is held at the actuator command that the
% nominal model associates with (v_i, kappa_j); a multisine is added to one
% actuator channel at a time and the noisy speed / yaw-rate measurements
% are recorded at the servo rate.  The experiment is repeated for
% cfg.id.nSamples plants drawn from the uncertainty set Theta (sample 1 is
% the nominal plant), which yields a family of 2x2 frequency responses
%       G(:,:,k,m) at grid point (i,j),  k = frequency, m = plant sample.
%   runFrdExperiments(cfg, level) runs the campaign for one level of the
%   envelope family (see sampleThetaClass); sample 1 is then the level
%   centre.  level = 0 (default) is the whole family.

if nargin < 2, level = 0; end
if isscalar(level), level = [level level]; end
rngState = rng; rng(cfg.seed + 1 + 10*level(1) + 5*(level(2) ~= level(1)));
vg = cfg.id.speedGrid; kg = cfg.id.curvGrid;
nv = numel(vg); nk = numel(kg); nS = cfg.id.nSamples;
dt = cfg.Ts; p = cfg.plant;

% Harmonic multisine: integer multiples of the base frequency.
w0 = cfg.id.freq(1);
harm = unique(max(1, round(cfg.id.freq / w0)));
w = harm * w0; nF = numel(w);
Tp = 2*pi / w0; nPer = round(Tp / dt); dt = Tp / nPer;   % exact periodicity
nDiscard = 2; nMeas = cfg.id.nPeriods;
t = (0:nPer-1) * dt;
phase = -pi * (1:nF) .* ((1:nF) - 1) / nF;               % Schroeder phases
emph = min(cfg.id.preEmphasis(2), abs(1 + 1i*w(:)*cfg.id.preEmphasis(1)));
ms = sum(emph .* cos(harm(:) * w0 * t + phase(:)), 1);   % per-unit-amplitude multisine
msPeak = max(abs(ms)); nLimited = 0;

P = sampleThetaClass(cfg, nS, 'design', level);
gRef = P.g(:,1) .* [P.aV(1); P.aR(1)];                   % reference vehicle of this level
G = zeros(2, 2, nF, nS, nv, nk);
uOp = zeros(2, nv, nk);
bins = harm + 1;

for i = 1:nv
    for j = 1:nk
        v0 = vg(i); r0 = v0 * kg(j);
        % steady-state actuator command of the reference vehicle, kept inside the limits
        u0 = [v0 * (1 + p.tauV*p.cvr*abs(r0)) / (p.Kv*gRef(1));
              r0 * (1 + p.tauR*p.crv*abs(v0)) / (p.Kr*gRef(2))];
        amp = cfg.id.excAmp;
        u0 = min(max(u0, p.uMin + msPeak*amp), p.uMax - msPeak*amp);
        uOp(:, i, j) = u0;
        for ch = 1:2
            X = zeros(7, nS);
            % start close to steady state to shorten the transient
            X(6,:) = P.aV * u0(1); X(7,:) = P.aR * u0(2);
            X(4,:) = v0; X(5,:) = r0;
            ySum = zeros(2, nPer, nS); uPrev = repmat(u0, 1, nS);
            for per = 1:(nDiscard + nMeas)
                for n = 1:nPer
                    if per > nDiscard        % sample, then apply u over [n, n+1)
                        y = X(4:5,:) + cfg.unc.noiseStd .* randn(2, nS);
                        ySum(:, n, :) = ySum(:, n, :) + reshape(y, 2, 1, nS);
                    end
                    u = repmat(u0, 1, nS);
                    u(ch,:) = u(ch,:) + amp(ch) * ms(n);
                    [uA, sat, rl] = actuatorLimit(u, uPrev, p, dt);
                    nLimited = nLimited + (per > nDiscard) * (any(sat) || any(rl));
                    uPrev = uA;
                    X = plantStep(X, uA, P.g, P, dt);
                end
            end
            U = fft(amp(ch) * ms);                       % 1 x nPer
            Y = fft(ySum / nMeas, [], 2);                % 2 x nPer x nS
            % the output is sampled before the held input is applied, so the
            % measured response includes the zero-order hold of the digital
            % servo exactly as the real loop sees it
            G(:, ch, :, :, i, j) = reshape(Y(:, bins, :) ./ U(bins), 2, 1, nF, nS);
        end
    end
    fprintf('  FRD experiments: speed row %d/%d done\n', i, nv);
end

if nLimited > 0
    warning('runFrdExperiments:limits', ...
        '%d excitation samples hit an actuator limit; FRD may be biased.', nLimited);
end
frdData = struct('speedGrid', vg, 'curvGrid', kg, 'freq', w, 'G', G, ...
    'uOp', uOp, 'theta', P, 'Ts', cfg.Ts, 'nLimited', nLimited, 'level', level, ...
    'note', 'G(out,in,freq,sample,iv,ik); sample 1 is the nominal plant');
rng(rngState);
end
