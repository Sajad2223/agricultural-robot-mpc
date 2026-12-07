function g = terrainGain(T, x, y)
%TERRAINGAIN Terrain factors [traction; turning] at (x,y) for a terrainField.
%   Optional fields of T (used by the stress scenarios of drawBenchmark):
%     grad, c0   linear softness gradient [1/m] about the point c0
%     box        [xmin xmax ymin ymax] region of fully soft soil (abrupt edge)
%     turn       second terrain struct that sets the turning factor alone
s = T.sBase;
if isfield(T, 'grad') && ~isempty(T.grad)
    s = s + T.grad(1) * (x - T.c0(1)) + T.grad(2) * (y - T.c0(2));
end
if ~isempty(T.cx)
    d2 = (x - T.cx).^2 + (y - T.cy).^2;
    s = s + max(T.depth .* exp(-0.5 * d2 ./ T.rad.^2));
end
if isfield(T, 'box') && ~isempty(T.box) && x >= T.box(1) && x <= T.box(2) && y >= T.box(3) && y <= T.box(4)
    s = 1;
end
s = min(max(s, 0), 1);
g = T.gHi - (T.gHi - T.gLo) * s;
if isfield(T, 'turn') && ~isempty(T.turn)
    g2 = terrainGain(T.turn, x, y); g(2) = g2(2);
end
end
