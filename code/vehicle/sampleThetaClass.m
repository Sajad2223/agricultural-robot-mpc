function P = sampleThetaClass(cfg, n, kind, level)
%SAMPLETHETACLASS Draw n vehicles from one level of the envelope family.
%   Level l contains the members of Theta whose low-frequency gain ratios
%       eta_c = g_c * alpha_c / gNom_c     (c = traction, turning)
%   are at least cfg.fam.etaMin(c, l+1).  Level 0 is the whole family and
%   reduces to sampleTheta.  `level` may also be a pair [lv lr] with separate
%   levels for traction and turning, e.g. [2 0] = traction level 2 with
%   unknown turning effectiveness.
%   kind = 'random'  uniform draws from Theta, kept when they are in the level
%          'design'  identification campaign for the level: sample 1 is the
%                    level centre, sample 2 the weakest member (gains at the
%                    thresholds, slow response, strong coupling), sample 3
%                    the strongest member, the rest random
if nargin < 4, level = 0; end
if isscalar(level), level = [level level]; end
if all(level == 0), P = sampleTheta(cfg, n, kind); return; end
p = cfg.plant; u = cfg.unc;
thr = [cfg.fam.etaMin(1, level(1) + 1); cfg.fam.etaMin(2, level(2) + 1)];
eta = @(Q) [Q.g(1,:) .* Q.aV; Q.g(2,:) .* Q.aR] ./ p.gNom;

P = sampleTheta(cfg, n, 'random');
f = fieldnames(P);
bad = find(any(eta(P) < thr, 1));
it = 0;
while ~isempty(bad)                 % rejection sampling, column by column
    it = it + 1;
    assert(it < 5000, 'sampleThetaClass: rejection sampling did not converge.');
    Q = sampleTheta(cfg, numel(bad), 'random');
    for i = 1:numel(f), P.(f{i})(:, bad) = Q.(f{i}); end
    bad = bad(any(eta(pickTheta(P, bad)) < thr, 1));
end

if strcmp(kind, 'design')
    assert(n >= 3, 'design sampling needs n >= 3');
    gHi = [u.gV(2); u.gR(2)];
    % 1: level centre
    P.g(:,1) = min(gHi, p.gNom .* (thr + cfg.fam.etaMax) / 2);
    P.aV(1) = 1; P.aR(1) = 1;
    P.tauV(1) = p.tauV; P.tauR(1) = p.tauR; P.cvr(1) = p.cvr; P.crv(1) = p.crv;
    % 2: weakest member
    P.g(:,2) = p.gNom .* thr / u.actGain(1);
    P.aV(2) = u.actGain(1); P.aR(2) = u.actGain(1);
    P.tauV(2) = p.tauV * u.tauScale(2); P.tauR(2) = p.tauR * u.tauScale(2);
    P.cvr(2) = p.cvr * u.couplingScale(2); P.crv(2) = p.crv * u.couplingScale(2);
    % 3: strongest member
    P.g(:,3) = gHi;
    P.aV(3) = u.actGain(2); P.aR(3) = u.actGain(2);
    P.tauV(3) = p.tauV * u.tauScale(1); P.tauR(3) = p.tauR * u.tauScale(1);
    P.cvr(3) = p.cvr * u.couplingScale(1); P.crv(3) = p.crv * u.couplingScale(1);
    P.slip(1:3) = 0; P.bias(1:3) = 0;
end
end
