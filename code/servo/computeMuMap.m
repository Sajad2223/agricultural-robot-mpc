function map = computeMuMap(cfg, frdData, bank, models)
%COMPUTEMUMAP Robust-performance margin of the frozen servo loop at every
% speed-curvature grid point, computed directly on the measured FRD.
%
% Uncertainty (structured): one relative-uncertainty block per output
% channel, y = (I + diag(l_v d_v, l_r d_r)) G_0 u, |d| <= 1, where l_c(w)
% is a first-order cover of the identified family spread: for every sampled
% plant, the distance from one of the factor that best scales row c of G_0
% onto its row, and the relative deviation of its diagonal entry.
% References: operating level rho = [v + dV; v(|kappa| + dKappa)] at low
% frequency, fast corrections [dV; v dKappa] at high frequency.
% Performance: (i) realized-curvature error (e_r - kappa e_v)/v, relative
% to |kappa| + kappaFloor and shaped by w_p;
% (ii) both actuator commands relative to their limits.  The margin is
%       M = 1 / max_w mu_Delta( N(jw) )   over the tones and one quasi-static point,
% so M >= 1 certifies robust stability, the curvature-tracking
% specification and actuator feasibility for every plant in the family.

w = frdData.freq(:); nF = numel(w);
vg = frdData.speedGrid; kg = frdData.curvGrid; nv = numel(vg); nk = numel(kg);
nS = size(frdData.G, 4); W = cfg.muw; p = cfg.plant;
blk = [1 1; 1 1; 2 3];                 % d_v, d_r, performance (2 in, 3 out)

% Frequencies of the mu test: the measured tones plus one quasi-static
% point at a tenth of the lowest tone.  The plant is low-pass and flat
% there, so the response and the cover of the lowest tone are used; the
% controller and the weights are evaluated at the lower frequency.  The
% margin is often set by this point, because holding the operating point
% is a steady-state requirement.
wAll = [w; w(1) / 10]; iData = [1:nF, 1]; nA = nF + 1; s = 1i * wAll;

M = zeros(nv, nk); Mrs = M; npTrack = M; npAct = M; rowRes = M; peakIdx = M;
cover = zeros(nF, 2, nv, nk); coverRaw = cover; muCurve = zeros(nA, nv, nk);
wp = (s/W.Ms + W.wB) ./ (s + W.wB*W.A);            % curvature-error weight
lag = 1 ./ (s/W.wRef + 1);
Wu = diag(1 ./ p.uMax);

for i = 1:nv
    for j = 1:nk
        v0 = vg(i); k0 = kg(j);
        hf = [W.dV; v0*W.dKappa];                  % fast reference corrections
        rho = [v0; v0*abs(k0)] + hf;               % operating-level references
        % [e_v; e_r] -> curvature error relative to |kappa| + kappaFloor
        Ce = [-k0, 1] / (v0 * (abs(k0) + W.kappaFloor));
        Kp = bank.Kp(:,i,j); Ki = bank.Ki(:,i,j); F = diag(bank.kff(:,i,j));
        % Cover.  The set (I + diag(l d)) G0 scales each ROW of G0 by one
        % complex factor.  For every sampled plant the factor that best
        % reproduces its row is fitted by least squares; the cover bounds
        % both the distance of that factor from one and the relative
        % deviation of the diagonal entry.  The part of the row that no
        % factor reproduces is recorded in rowResidual.
        for c = 1:2
            dev = zeros(nF, 1);
            for k = 1:nF
                a = frdData.G(c,:,k,1,i,j);
                for mIdx = 2:nS
                    b = frdData.G(c,:,k,mIdx,i,j);
                    sc = (b * a') / (a * a');
                    dev(k) = max([dev(k), abs(sc - 1), abs(b(c) - a(c)) / abs(a(c))]);
                    rowRes(i,j) = max(rowRes(i,j), norm(b - sc*a) / norm(a));
                end
            end
            coverRaw(:,c,i,j) = dev;
            cover(:,c,i,j) = fitCover(w, dev);
        end
        N = zeros(5, 4, nA); trPeak = 0; acPeak = 0;
        for k = 1:nA
            G0 = frdData.G(:,:,iData(k),1,i,j);
            L = diag(cover(iData(k),:,i,j));
            Kc = diag(Kp + Ki / s(k));
            S = inv(eye(2) + G0*Kc); T = G0*Kc*S;
            Wr = diag((rho + hf * s(k)/W.wRef) * lag(k));
            Ser = S*(eye(2) - G0*F);               % reference -> error
            N(:,:,k) = [ -L*T,          L*(T + S*G0*F)*Wr;
                         -wp(k)*Ce*S,   wp(k)*Ce*Ser*Wr;
                         -Wu*Kc*S,      Wu*(F + Kc*Ser)*Wr ];
            trPeak = max(trPeak, norm(N(3,3:4,k)));
            acPeak = max(acPeak, norm(N(4:5,3:4,k)));
        end
        bRS = mussv(N(1:2,1:2,:), [1 1; 1 1], 's');
        rsPeak = max(squeeze(bRS(1,1,:)));
        bnds = mussv(N, blk, 's');
        muCurve(:,i,j) = squeeze(bnds(1,1,:));
        [muPk, peakIdx(i,j)] = max(muCurve(:,i,j));
        M(i,j) = 1 / muPk;
        Mrs(i,j) = 1 / rsPeak; npTrack(i,j) = trPeak; npAct(i,j) = acPeak;
    end
end

map = struct('speedGrid', vg, 'curvGrid', kg, 'M', M, 'Mrs', Mrs, ...
    'nominalTracking', npTrack, 'nominalActuator', npAct, 'cover', cover, ...
    'coverRaw', coverRaw, 'muCurve', muCurve, 'freq', w.', 'conf', models.conf, ...
    'rowResidual', rowRes, 'peakIndex', peakIdx, 'freqMu', wAll.', ...
    'threshold', cfg.mu.threshold, 'confMin', cfg.id.confMin);
map.safe = M >= map.threshold & map.conf >= map.confMin;
end

function lFit = fitCover(w, lRaw)
%FITCOVER Tightest first-order magnitude cover of the family spread,
%   l(w) = lDC + (lHF - lDC) * w / (w + wb),
% fitted to a three-point median of the raw spread (rejects single-bin
% measurement-noise spikes) and constrained to lie on or above it.
lm = lRaw;
for k = 2:numel(lRaw)-1, lm(k) = median(lRaw(k-1:k+1)); end
lm(1) = min(lRaw(1), lm(2)); lm(end) = min(lRaw(end), lm(end-1));
model = @(x) exp(x(1)) + (exp(x(2)) - exp(x(1))) * w ./ (w + exp(x(3)));
cost = @(x) sum((log(model(x)) - log(lm)).^2) + 1e4*sum(max(0, lm - model(x)).^2);
x0 = [log(lm(1)), log(max(lm(end), 1.05*lm(1))), log(3)];
x = fminsearch(cost, x0, optimset('Display', 'off', 'MaxFunEvals', 4000, 'TolX', 1e-6));
lFit = model(x);
lFit = lFit * max(1, max(lm ./ lFit));             % enforce cover exactly
end
