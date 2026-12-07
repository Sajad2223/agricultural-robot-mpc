function path = pathFromPrimitives(p0, psi0, prims, ds)
%PATHFROMPRIMITIVES Line/arc path.  prims = [length, curvature] per row.
len = sum(prims(:,1));
n = max(2, round(len / ds) + 1);
s = (0:n-1).' * ds;
edges = [0; cumsum(prims(:,1))];
kappa = zeros(n, 1);
for i = 1:size(prims, 1)
    in = s >= edges(i) - 1e-9 & s < edges(i+1) - 1e-9;
    kappa(in) = prims(i, 2);
end
kappa(s >= edges(end) - 1e-9) = prims(end, 2);
% curvature is piecewise constant between samples: shift so that kappa(k)
% applies on [s_k, s_k+1) and integrate exactly
psi = psi0 + [0; cumsum(kappa(1:end-1)) * ds];
dk = 0.5 * kappa(1:end-1) * ds;
chord = ds * ones(n-1, 1);
nz = abs(dk) > 1e-9;
chord(nz) = ds * sin(dk(nz)) ./ dk(nz);
psiMid = psi(1:end-1) + dk;
x = p0(1) + [0; cumsum(chord .* cos(psiMid))];
y = p0(2) + [0; cumsum(chord .* sin(psiMid))];
path = struct('x', x, 'y', y, 'psi', psi, 'kappa', kappa, 's', s, 'ds', ds, ...
    'vDes', zeros(n, 1));
end
