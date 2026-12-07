function field = loadField(cfg)
%LOADFIELD Farm map, corner-node grid and plant-row rectangles (pixels).
%   field.points      480x2 corner nodes [x_img y_img]; node id = (col-1)*rows + row
%   field.rectangles  120x4 plant-row rectangles [xmin ymin w h]
%   field.G           undirected lane graph over the nodes (weights in metres)
field.image = imread(fullfile(cfg.paths.farm, 'farm_map.jpg'));
field.points = readmatrix(fullfile(cfg.paths.farm, 'plant_corner_points.txt'));
field.points = field.points(:, 1:2);
field.rows = cfg.farm.rows; field.cols = cfg.farm.cols;
assert(size(field.points, 1) == field.rows * field.cols, 'Unexpected node count.');
field.rectangles = reconstructRectangles(field.points);
field.m2px = cfg.farm.m2px;

% lane graph: 4-neighbour grid over the corner nodes
r = field.rows; c = field.cols; s = []; t = [];
for j = 1:c
    for i = 1:r
        n = (j-1)*r + i;
        if i < r, s(end+1) = n; t(end+1) = n + 1; end %#ok<AGROW>
        if j < c, s(end+1) = n; t(end+1) = n + r; end %#ok<AGROW>
    end
end
w = vecnorm(field.points(s,:) - field.points(t,:), 2, 2) / field.m2px;
field.G = graph(s, t, w, r*c);
end

function rectangles = reconstructRectangles(points)
% The corner file stores 40-row blocks: for each plant column, ten
% (top, bottom) pairs of left corners followed by ten pairs of right ones.
rectangles = zeros(0, 4);
for b = 1:floor(size(points, 1) / 40)
    o = (b - 1) * 40;
    for k = 1:10
        cn = [points(o + 2*k - 1, :); points(o + 2*k, :); ...
              points(o + 20 + 2*k - 1, :); points(o + 20 + 2*k, :)];
        lo = min(cn, [], 1); hi = max(cn, [], 1);
        if all(hi > lo), rectangles(end+1, :) = [lo, hi - lo]; end %#ok<AGROW>
    end
end
end
