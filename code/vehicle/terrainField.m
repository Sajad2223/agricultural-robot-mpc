function T = terrainField(cfg, bbox, nPatch)
%TERRAINFIELD Random spatial soil-softness field on a bounding box.
%   T = terrainField(cfg, [xmin xmax ymin ymax], nPatch) draws a base
%   softness level and nPatch smooth soft-soil patches.  Softness s in [0,1]
%   maps linearly onto the identified terrain-factor ranges, so the field
%   never leaves the uncertainty set Theta.  Evaluate with terrainGain.
T.sBase = 0.35 * rand;
T.gHi = [cfg.unc.gV(2); cfg.unc.gR(2)];
T.gLo = [cfg.unc.gV(1); cfg.unc.gR(1)];
w = bbox(2) - bbox(1); h = bbox(4) - bbox(3);
T.cx = bbox(1) + w*rand(1, nPatch);
T.cy = bbox(3) + h*rand(1, nPatch);
scale = max(min(w, h), 4);
T.rad = scale * (0.08 + 0.12*rand(1, nPatch));          % patch radius [m]
T.depth = (1 - T.sBase) * (0.4 + 0.6*rand(1, nPatch));  % added softness
end
