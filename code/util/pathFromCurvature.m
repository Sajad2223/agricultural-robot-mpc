function path = pathFromCurvature(p0, psi0, kappaOfS, len, ds)
%PATHFROMCURVATURE Sampled path with exact heading/curvature bookkeeping.
%   p0 = [x y], psi0 start heading, kappaOfS handle or vector of curvature
%   on the grid s = 0:ds:len.  Position is integrated with the midpoint
%   heading, which is exact for piecewise-constant curvature.
n = max(2, round(len / ds) + 1);
s = (0:n-1).' * ds;
if isa(kappaOfS, 'function_handle'), kappa = kappaOfS(s); else, kappa = kappaOfS(:); end
kappa = kappa(1:n);
psi = psi0 + [0; cumsum(0.5*(kappa(1:end-1) + kappa(2:end))) * ds];
psiMid = 0.5*(psi(1:end-1) + psi(2:end));
dk = 0.5*(psi(2:end) - psi(1:end-1));
chord = ds * ones(n-1, 1);
nz = abs(dk) > 1e-9;
chord(nz) = ds * sin(dk(nz)) ./ dk(nz);
x = p0(1) + [0; cumsum(chord .* cos(psiMid))];
y = p0(2) + [0; cumsum(chord .* sin(psiMid))];
path = struct('x', x, 'y', y, 'psi', psi, 'kappa', kappa, 's', s, 'ds', ds, ...
    'vDes', zeros(n, 1));
end
