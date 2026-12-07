function P = sampleTheta(cfg, n, kind)
%SAMPLETHETA Draw n plant-parameter vectors from the uncertainty set Theta.
%   kind = 'nominal'  n copies of the nominal plant
%          'random'   uniform draws from Theta (uses the current rng state)
%          'design'   identification campaign: sample 1 is nominal, samples
%                     2-3 are the low/high-gain corners, the rest uniform
%   P.g (2-by-n) holds homogeneous terrain factors [traction; turning];
%   spatially varying terrain is handled separately by terrainField.
if nargin < 3, kind = 'random'; end
p = cfg.plant; u = cfg.unc;
one = ones(1, n);
U = @(lim) lim(1) + (lim(2) - lim(1)) * rand(1, n);

switch kind
    case 'nominal'
        g = p.gNom*one; aV = one; aR = one; tS = [one; one]; cS = [one; one];
        slip = 0*one; bias = 0*one;
    case {'random','design'}
        g = [U(u.gV); U(u.gR)]; aV = U(u.actGain); aR = U(u.actGain);
        tS = [U(u.tauScale); U(u.tauScale)];
        cS = [U(u.couplingScale); U(u.couplingScale)];
        slip = U(u.slipCoeff); bias = u.yawBias * (2*rand(1,n) - 1);
        if strcmp(kind, 'design')
            assert(n >= 3, 'design sampling needs n >= 3');
            g(:,1) = p.gNom; aV(1) = 1; aR(1) = 1; tS(:,1) = 1; cS(:,1) = 1;
            g(:,2) = [u.gV(1); u.gR(1)]; aV(2) = u.actGain(1); aR(2) = u.actGain(1);
            tS(:,2) = u.tauScale(2); cS(:,2) = u.couplingScale(2);
            g(:,3) = [u.gV(2); u.gR(2)]; aV(3) = u.actGain(2); aR(3) = u.actGain(2);
            tS(:,3) = u.tauScale(1); cS(:,3) = u.couplingScale(1);
            slip(1:3) = 0; bias(1:3) = 0;
        end
    otherwise
        error('Unknown kind "%s".', kind);
end
P = struct('g', g, 'aV', aV, 'aR', aR, ...
    'tauV', p.tauV*tS(1,:), 'tauR', p.tauR*tS(2,:), ...
    'tauAv', p.tauAv*one, 'tauAr', p.tauAr*one, ...
    'Kv', p.Kv*one, 'Kr', p.Kr*one, ...
    'cvr', p.cvr*cS(1,:), 'crv', p.crv*cS(2,:), ...
    'slip', slip, 'bias', bias);
end
