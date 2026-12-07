function loc = locateOnPath(path, pose, idxPrev)
%LOCATEONPATH Nearest path sample ahead of the previous one and the
% path-frame errors e_y (signed cross-track) and e_psi (heading).
i0 = max(1, idxPrev - 5); i1 = min(numel(path.s), idxPrev + 80);
d2 = (path.x(i0:i1) - pose(1)).^2 + (path.y(i0:i1) - pose(2)).^2;
[~, j] = min(d2);
idx = i0 + j - 1;
psiR = path.psi(idx);
loc.idx = idx;
loc.ey = -(pose(1) - path.x(idx)) * sin(psiR) + (pose(2) - path.y(idx)) * cos(psiR);
loc.epsi = wrapPi(pose(3) - psiR);
end
