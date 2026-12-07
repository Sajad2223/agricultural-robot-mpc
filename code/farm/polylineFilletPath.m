function path = polylineFilletPath(pts, R, ds)
%POLYLINEFILLETPATH Uniformly sampled path through a polyline whose
% interior vertices are rounded by tangent circular arcs.
%   pts  n-by-2 vertices [m];  R  n-by-1 fillet radii (0 = sharp/no fillet,
%   entries 1 and n ignored);  ds sample spacing [m]
% Positions, headings and curvatures are evaluated from the exact line/arc
% geometry, so the path does not drift from the vertices.
n = size(pts, 1);
d = diff(pts, 1, 1); len = vecnorm(d, 2, 2);
psiSeg = atan2(d(:,2), d(:,1));
tIn = zeros(n, 1);                      % tangent length consumed at each vertex
th = zeros(n, 1);
for j = 2:n-1
    th(j) = wrapPi(psiSeg(j) - psiSeg(j-1));
    if R(j) > 0 && abs(th(j)) > 1e-6
        tIn(j) = R(j) * tan(abs(th(j)) / 2);
    else
        R(j) = 0;
    end
end
% primitive list: [type(0 line,1 arc), length, x0, y0, psi0, kappa]
prim = zeros(0, 6);
for j = 1:n-1
    L = len(j) - tIn(j) - tIn(j+1);
    p0 = pts(j,:) + tIn(j) * [cos(psiSeg(j)), sin(psiSeg(j))];
    if L > 1e-9, prim(end+1, :) = [0, L, p0, psiSeg(j), 0]; end %#ok<AGROW>
    if j < n-1 && R(j+1) > 0
        a0 = pts(j+1,:) - tIn(j+1) * [cos(psiSeg(j)), sin(psiSeg(j))];
        prim(end+1, :) = [1, R(j+1)*abs(th(j+1)), a0, psiSeg(j), sign(th(j+1))/R(j+1)]; %#ok<AGROW>
    end
end
edges = [0; cumsum(prim(:,2))]; Ltot = edges(end);
s = (0:ds:Ltot).';
if Ltot - s(end) > 1e-6, s(end+1) = Ltot; end
m = numel(s); x = zeros(m,1); y = x; psi = x; kappa = x;
ip = 1;
for i = 1:m
    while ip < size(prim,1) && s(i) > edges(ip+1) + 1e-12, ip = ip + 1; end
    u = s(i) - edges(ip); k = prim(ip, 6); p0 = prim(ip, 3:4); a = prim(ip, 5);
    if prim(ip,1) == 0
        x(i) = p0(1) + u*cos(a); y(i) = p0(2) + u*sin(a); psi(i) = a;
    else
        x(i) = p0(1) + (sin(a + k*u) - sin(a)) / k;
        y(i) = p0(2) - (cos(a + k*u) - cos(a)) / k;
        psi(i) = a + k*u;
    end
    kappa(i) = k;
end
path = struct('x', x, 'y', y, 'psi', psi, 'kappa', kappa, 's', s, 'ds', ds, 'vDes', zeros(m,1));
end
