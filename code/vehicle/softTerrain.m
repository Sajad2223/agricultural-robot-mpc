function T = softTerrain(cfg, drop)
%SOFTTERRAIN Homogeneous soil at the soft end of the identified range.
%   softTerrain(cfg, drop) lowers the terrain factors further by drop
%   ([traction; turning]), i.e. outside the identified family.
if nargin < 2, drop = [0; 0]; end
T = struct('sBase', 1, 'gHi', [cfg.unc.gV(2); cfg.unc.gR(2)], ...
    'gLo', [cfg.unc.gV(1); cfg.unc.gR(1)] - drop(:), 'cx', [], 'cy', [], 'rad', [], 'depth', []);
end
