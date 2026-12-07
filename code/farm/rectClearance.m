function [d, inside] = rectClearance(xy, rects)
%RECTCLEARANCE Distance from each point to the nearest rectangle
% [xmin ymin w h] (same units); 0 inside.  inside flags interior points.
d = inf(size(xy, 1), 1); inside = false(size(xy, 1), 1);
for i = 1:size(rects, 1)
    dx = max([rects(i,1) - xy(:,1), zeros(size(xy,1),1), xy(:,1) - (rects(i,1) + rects(i,3))], [], 2);
    dy = max([rects(i,2) - xy(:,2), zeros(size(xy,1),1), xy(:,2) - (rects(i,2) + rects(i,4))], [], 2);
    di = hypot(dx, dy);
    inside = inside | di == 0;
    d = min(d, di);
end
end
