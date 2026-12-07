function cap = envCap(env, kappa, level)
%ENVCAP Speed cap of an envelope at curvature(s) kappa.
%   cap = envCap(env, kappa)          single envelope (env.vCap)
%   cap = envCap(env, kappa, level)   member `level` (0-based, scalar or one
%                                     per element of kappa) of an envelope
%                                     family (env.vCapFam, one row per level)
% Levels are discrete: each row is certified for its own class of vehicles,
% so there is no interpolation between rows.
kAbs = min(abs(kappa), env.kq(end));
if nargin < 3 || isempty(level) || ~isfield(env, 'vCapFam')
    cap = interp1(env.kq, env.vCap, kAbs);
    return;
end
row = min(max(round(level), 0), size(env.vCapFam, 1) - 1) + 1;
if isscalar(row), row = repmat(row, size(kAbs)); end
cap = zeros(size(kAbs));
for l = unique(row(:)).'
    idx = row == l;
    cap(idx) = interp1(env.kq, env.vCapFam(l, :), kAbs(idx));
end
end
