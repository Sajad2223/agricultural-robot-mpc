function est = gainEstimator(cfg, est, y, u)
%GAINESTIMATOR Lower bounds on the low-frequency gain ratios of the speed
% and yaw-rate channels, from the signals the servo already has.
%   est = gainEstimator(cfg)              initial state
%   est = gainEstimator(cfg, est, y, u)   one update per outer period with
%        y  measured [v; r], period mean
%        u  applied actuator command [u_v; u_r], period mean
%
% The gain ratio of channel c is eta_c = (realized output) / (output of the
% reference vehicle driven by the same actuator command).  It is estimated
% by least squares with exponential forgetting.  Every choice below errs
% toward a SMALLER ratio, so est.lcb is a lower bound for the vehicles of
% the identified family:
%   - the reference output is the largest of two lagged copies of u, with
%     the fastest and the slowest response of the family, at the start and
%     at the end of the period;
%   - the measured output is referred to the uncoupled gain with the
%     smallest coupling of the family;
%   - a fixed allowance cfg.est.eps covers noise and residual transients.
% est.valid(c) is true only while channel c has been excited recently, so
% the yaw-rate bound exists only during and just after a turn.
if nargin < 2
    z = [0; 0];
    est = struct('umF', z, 'umS', z, 'Sxy', z, 'Sxx', z, 'eta', [NaN; NaN], ...
        'lcb', [NaN; NaN], 'valid', [false; false]);
    return;
end
p = cfg.plant; un = cfg.unc; e = cfg.est; T = cfg.Tmpc;
y = y(:); u = u(:);
tau = [p.tauV; p.tauR]; tauA = [p.tauAv; p.tauAr];
aF = 1 - exp(-T ./ (un.tauScale(1) * tau + tauA));
aS = 1 - exp(-T ./ (un.tauScale(2) * tau + tauA));
umPrev = max(abs(est.umF), abs(est.umS));          % lagged command at the start of the period
est.umF = est.umF + aF .* (u - est.umF);
est.umS = est.umS + aS .* (u - est.umS);
% y is a mean over the period, so the reference output must not be smaller
% than the lagged command at either end of the period (matters when the
% command falls)
den = [p.Kv; p.Kr] .* p.gNom .* max(umPrev, max(abs(est.umF), abs(est.umS)));
cMin = un.tauScale(1) * un.couplingScale(1);
num = [y(1) * (1 + cMin * p.tauV * p.cvr * abs(y(2)));
       y(2) * (1 + cMin * p.tauR * p.crv * abs(y(1)))] .* sign(est.umS);
lam = exp(-T / e.tauF);
est.Sxy = lam * est.Sxy + den .* num;
est.Sxx = lam * est.Sxx + den .^ 2;
est.valid = est.Sxx >= e.infoMin(:);
est.eta = est.Sxy ./ max(est.Sxx, eps);
est.lcb = est.eta - e.eps;
end
