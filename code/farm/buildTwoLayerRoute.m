function [xyPixel, serviceOps, layerTable] = buildTwoLayerRoute(nodes, field, servicedNodes, opts)
%BUILDTWOLAYERROUTE Build a plant-safe two-layer farm route (pixel units).
%
% Layer 1, transit: high-clearance lane centers between plant rows/columns.
% Layer 2, turn_service: plant-side turn/operation waypoints that go around
% the green plant strips instead of cutting through them.
%
% opts.targetRectOfNode (optional containers.Map node -> rectangle index)
% fixes the plant-row rectangle served at each serviced node, so that the
% target set does not depend on the visiting order.  Corner fillets are
% added later by routeToLegs; set opts.transitCurvatureMaxMInv = 0 here.

if nargin < 3 || isempty(servicedNodes)
    servicedNodes = [];
end
if nargin < 4 || isempty(opts)
    opts = struct();
end
opts = defaultTwoLayerOptions(opts);

nodes = nodes(:).';
nodes = nodes(isfinite(nodes) & nodes >= 1 & nodes <= size(field.points, 1));
nodes = round(nodes);
servicedNodes = unique(round(servicedNodes(:).'));

serviceOps = emptyServiceOperationStruct();
layerRows = {};
if numel(nodes) < 2
    xyPixel = field.points(nodes, :);
    layerTable = layerRowsToTable(layerRows);
    return;
end

edgeOrientation = strings(numel(nodes) - 1, 1);
for i = 1:numel(edgeOrientation)
    edgeOrientation(i) = graphEdgeOrientation(nodes(i), nodes(i+1), field.rows);
end

transitPoints = zeros(numel(nodes), 2);
for i = 1:numel(nodes)
    prevOrientation = "";
    nextOrientation = "";
    if i > 1
        prevOrientation = edgeOrientation(i-1);
    end
    if i < numel(nodes)
        nextOrientation = edgeOrientation(i);
    end
    transitPoints(i, :) = transitPointForRouteNode(nodes(i), prevOrientation, nextOrientation, field);
end

xyPixel = transitPoints(1, :);
layerRows = appendLayerRow(layerRows, size(xyPixel, 1), nodes(1), "transit", ...
    "transit_start", xyPixel(end, :));
usedPlantRectangles = [];
for i = 2:numel(nodes)
    xyPixel = appendRouteTransition(xyPixel, transitPoints(i, :), false, false, field);
    layerRows = appendLayerRow(layerRows, size(xyPixel, 1), nodes(i), "transit", ...
        "transit_route_node", xyPixel(end, :));

    if ismember(nodes(i), servicedNodes)
        prevTransit = transitPoints(max(i - 1, 1), :);
        nextTransit = transitPoints(min(i + 1, numel(nodes)), :);
        [op, opPoints] = serviceTurnOperationForNode(nodes(i), transitPoints(i, :), ...
            prevTransit, nextTransit, field, opts, usedPlantRectangles);
        usedPlantRectangles(end+1) = op.plant_rect_index; %#ok<AGROW>

        for k = 1:size(opPoints.xy, 1)
            xyPixel = appendRouteTransition(xyPixel, opPoints.xy(k, :), true, true, field);
            layerRows = appendLayerRow(layerRows, size(xyPixel, 1), nodes(i), ...
                "turn_service", opPoints.role(k), xyPixel(end, :));
            switch opPoints.role(k)
                case {"operation_pass_start", "operation_loop_start"}
                    op.pass_start_waypoint_index = size(xyPixel, 1);
                case {"operation_pass_end", "operation_loop_complete"}
                    op.pass_end_waypoint_index = size(xyPixel, 1);
                case "turn_exit"
                    op.return_waypoint_index = size(xyPixel, 1);
            end
        end

        xyPixel = appendRouteTransition(xyPixel, transitPoints(i, :), true, false, field);
        layerRows = appendLayerRow(layerRows, size(xyPixel, 1), nodes(i), "transit", ...
            "return_to_transit", xyPixel(end, :));
        serviceOps(end+1) = op; %#ok<AGROW>
    end
end

[xyPixel, serviceOps] = applyTransitCurvatureFillets(xyPixel, serviceOps, field, opts);
xyPixel = projectPointsOutsidePlantInteriors(xyPixel, field.rectangles, opts.plantClearancePixel);
xyPixel = removeShortCorridorSteps(xyPixel, 0.5);
layerTable = layerRowsToTable(layerRows);
end

function opts = defaultTwoLayerOptions(opts)
if ~isfield(opts, 'plantClearancePixel'), opts.plantClearancePixel = 3.0; end
if ~isfield(opts, 'serviceLaneClearancePixel'), opts.serviceLaneClearancePixel = 18.0; end
if ~isfield(opts, 'turnHeadlandClearancePixel'), opts.turnHeadlandClearancePixel = 18.0; end
if ~isfield(opts, 'servicePassMinPixel'), opts.servicePassMinPixel = 82.0; end
if ~isfield(opts, 'servicePassMaxPixel'), opts.servicePassMaxPixel = 122.0; end
if ~isfield(opts, 'serviceDwellTimeS'), opts.serviceDwellTimeS = 5.0; end
if ~isfield(opts, 'transitCurvatureMaxMInv'), opts.transitCurvatureMaxMInv = 1.0; end
if ~isfield(opts, 'fullFarmMeterPerPixel'), opts.fullFarmMeterPerPixel = 0.1; end
if ~isfield(opts, 'transitArcSpacingPixel'), opts.transitArcSpacingPixel = 3.0; end
if ~isfield(opts, 'transitFilletMinClearancePixel'), opts.transitFilletMinClearancePixel = 18.0; end
end

function ops = emptyServiceOperationStruct()
ops = struct('node_id', {}, 'operation_type', {}, 'graph_x_img', {}, 'graph_y_img', {}, ...
    'high_x_img', {}, 'high_y_img', {}, 'plant_rect_index', {}, 'plant_side', {}, ...
    'lane_clearance_pixel', {}, 'turn_entry_img', {}, 'pass_start_img', {}, ...
    'pass_end_img', {}, 'opposite_pass_start_img', {}, 'opposite_pass_end_img', {}, ...
    'turn_exit_img', {}, 'operation_loop_img', {}, 'pass_length_pixel', {}, ...
    'dwell_time_s', {}, 'pass_start_waypoint_index', {}, 'pass_end_waypoint_index', {}, ...
    'return_waypoint_index', {});
end

function [op, opPoints] = serviceTurnOperationForNode(node, transitPoint, prevTransit, nextTransit, field, opts, usedPlantRectangles)
if nargin < 7
    usedPlantRectangles = [];
end
raw = double(field.points(node, :));
if isfield(opts, 'targetRectOfNode') && isKey(opts.targetRectOfNode, node)
    rectIdx = opts.targetRectOfNode(node);
else
    rectIdx = nearestServicePlantRectangle(raw, field.rectangles, usedPlantRectangles);
end
rect = double(field.rectangles(rectIdx, :));
xmin = rect(1);
xmax = rect(1) + rect(3);
ymin = rect(2);
ymax = rect(2) + rect(4);

leftLaneX = plantSideLaneX(rect, field.rectangles, field, opts, "left");
rightLaneX = plantSideLaneX(rect, field.rectangles, field, opts, "right");
if abs(transitPoint(1) - leftLaneX) <= abs(transitPoint(1) - rightLaneX)
    nearLaneX = leftLaneX;
    farLaneX = rightLaneX;
    side = "left";
else
    nearLaneX = rightLaneX;
    farLaneX = leftLaneX;
    side = "right";
end

topY = max(5, ymin - opts.turnHeadlandClearancePixel);
bottomY = min(size(field.image, 1) - 5, ymax + opts.turnHeadlandClearancePixel);
entryFromTop = abs(transitPoint(2) - ymin) <= abs(transitPoint(2) - ymax);

if entryFromTop
    loopPoints = [nearLaneX, topY;
        nearLaneX, bottomY;
        farLaneX, bottomY;
        farLaneX, topY;
        nearLaneX, topY];
else
    loopPoints = [nearLaneX, bottomY;
        nearLaneX, topY;
        farLaneX, topY;
        farLaneX, bottomY;
        nearLaneX, bottomY];
end
loopPoints = expandLoopUntilCollisionFree(loopPoints, rect, field, opts);
loopPoints = projectPointsOutsidePlantInteriors(loopPoints, field.rectangles, opts.plantClearancePixel);
turnEntry = loopPoints(1, :);
passStart = loopPoints(1, :);
passEnd = loopPoints(2, :);
oppositePassStart = loopPoints(3, :);
oppositePassEnd = loopPoints(4, :);
turnExit = loopPoints(5, :);
loopLength = sum(vecnorm(diff(loopPoints, 1, 1), 2, 2));

op = emptyServiceOperationStruct();
op(1).node_id = double(node);
op.operation_type = "plant_row_circumnavigation_operation";
op.graph_x_img = raw(1);
op.graph_y_img = raw(2);
op.high_x_img = transitPoint(1);
op.high_y_img = transitPoint(2);
op.plant_rect_index = rectIdx;
op.plant_side = side;
op.lane_clearance_pixel = opts.serviceLaneClearancePixel;
op.turn_entry_img = turnEntry;
op.pass_start_img = passStart;
op.pass_end_img = passEnd;
op.opposite_pass_start_img = oppositePassStart;
op.opposite_pass_end_img = oppositePassEnd;
op.turn_exit_img = turnExit;
op.operation_loop_img = loopPoints;
op.pass_length_pixel = loopLength;
op.dwell_time_s = opts.serviceDwellTimeS;
op.pass_start_waypoint_index = NaN;
op.pass_end_waypoint_index = NaN;
op.return_waypoint_index = NaN;

opPoints.xy = loopPoints;
opPoints.role = ["operation_loop_start"; "near_side_pass_end"; ...
    "turn_around_far_end"; "opposite_side_pass_end"; "operation_loop_complete"];
end

function loopPoints = expandLoopUntilCollisionFree(loopPoints, rect, field, opts)
xmin = rect(1);
xmax = rect(1) + rect(3);
ymin = rect(2);
ymax = rect(2) + rect(4);
nearX0 = loopPoints(1, 1);
farX0 = loopPoints(3, 1);
baseTop = ymin - opts.turnHeadlandClearancePixel;
baseBottom = ymax + opts.turnHeadlandClearancePixel;
useTopFirst = loopPoints(1, 2) < 0.5 * (ymin + ymax);
for pass = 1:10
    if loopPlantHitCount(loopPoints, field.rectangles) == 0
        break;
    end
    grow = pass * max(opts.plantClearancePixel, 3.0);
    topY = max(5, baseTop - grow);
    bottomY = min(size(field.image, 1) - 5, baseBottom + grow);
    if useTopFirst
        loopPoints = [nearX0, topY; nearX0, bottomY; farX0, bottomY; farX0, topY; nearX0, topY];
    else
        loopPoints = [nearX0, bottomY; nearX0, topY; farX0, topY; farX0, bottomY; nearX0, bottomY];
    end
end
end

function hitCount = loopPlantHitCount(loopPoints, rectangles)
hitCount = 0;
for i = 1:(size(loopPoints, 1) - 1)
    hitCount = hitCount + segmentPlantHitCount(loopPoints(i, :), loopPoints(i+1, :), rectangles);
end
end

function point = transitPointForRouteNode(node, prevOrientation, nextOrientation, field)
% Transit lanes are centred on the LOCAL gap beside the plant row of the
% node (plant columns are not perfectly aligned from row to row).  A node
% that is only passed vertically is placed in the adjacent headland, so
% the sideways shift between two row-local lanes happens in open ground.
[rowIdx, colIdx] = graphNodeSubscripts(node, field.rows);
point = field.points(node, :);
orientations = [string(prevOrientation), string(nextOrientation)];
hasHorizontal = any(orientations == "horizontal");
hasVertical = any(orientations == "vertical");
if hasHorizontal && hasVertical
    point = [localColumnLaneX(colIdx, rowIdx, field), corridorRowLaneY(rowIdx, field)];
elseif hasHorizontal
    point(2) = corridorRowLaneY(rowIdx, field);
elseif hasVertical
    point(1) = localColumnLaneX(colIdx, rowIdx, field);
    if mod(rowIdx, 2) == 1
        point(2) = point(2) - field.headShiftPx;      % top corner: move up
    else
        point(2) = point(2) + field.headShiftPx;      % bottom corner: move down
    end
    point(2) = min(max(point(2), 5), size(field.image, 1) - 5);
end
point = projectPointsOutsidePlantInteriors(point, field.rectangles, 3.0);
end

function x = localColumnLaneX(colIdx, rowIdx, field)
nR = field.rows / 2; nC = field.cols / 2;
k = ceil(rowIdx / 2); m = ceil(colIdx / 2);
rect = @(kk, mm) double(field.rectangles((mm - 1) * nR + kk, :));
r = rect(k, m);
if mod(colIdx, 2) == 1                               % lane on the left
    if m == 1
        x = r(1) - field.laneClearPx;
    else
        rl = rect(k, m - 1);
        x = 0.5 * (rl(1) + rl(3) + r(1));
    end
else                                                 % lane on the right
    if m == nC
        x = r(1) + r(3) + field.laneClearPx;
    else
        rr = rect(k, m + 1);
        x = 0.5 * (r(1) + r(3) + rr(1));
    end
end
x = min(max(x, 5), size(field.image, 2) - 5);
end

function x = plantSideLaneX(rect, rectangles, field, opts, side)
xmin = rect(1);
xmax = rect(1) + rect(3);
ymin = rect(2);
ymax = rect(2) + rect(4);
overlap = rectangles(:,2) < ymax & (rectangles(:,2) + rectangles(:,4)) > ymin;
sameRect = rectangles(:,1) == rect(1) & rectangles(:,2) == rect(2) & ...
    rectangles(:,3) == rect(3) & rectangles(:,4) == rect(4);
overlap = overlap & ~sameRect;
if side == "left"
    neighborRight = rectangles(:,1) + rectangles(:,3);
    candidates = overlap & neighborRight <= xmin;
    if any(candidates)
        nearestRight = max(neighborRight(candidates));
        x = 0.5 * (nearestRight + xmin);
    else
        x = xmin - opts.serviceLaneClearancePixel;
    end
else
    neighborLeft = rectangles(:,1);
    candidates = overlap & neighborLeft >= xmax;
    if any(candidates)
        nearestLeft = min(neighborLeft(candidates));
        x = 0.5 * (xmax + nearestLeft);
    else
        x = xmax + opts.serviceLaneClearancePixel;
    end
end
x = min(max(x, 5), size(field.image, 2) - 5);
end

function rectIdx = nearestServicePlantRectangle(point, rectangles, usedPlantRectangles)
if nargin < 3
    usedPlantRectangles = [];
end
center = [rectangles(:,1) + 0.5 * rectangles(:,3), rectangles(:,2) + 0.5 * rectangles(:,4)];
dx = max([rectangles(:,1) - point(1), zeros(size(rectangles, 1), 1), ...
    point(1) - (rectangles(:,1) + rectangles(:,3))], [], 2);
dy = max([rectangles(:,2) - point(2), zeros(size(rectangles, 1), 1), ...
    point(2) - (rectangles(:,2) + rectangles(:,4))], [], 2);
outsideDistance = hypot(dx, dy);
centerPenalty = 0.005 * vecnorm(center - point, 2, 2);
score = outsideDistance + centerPenalty;
usedPlantRectangles = usedPlantRectangles(isfinite(usedPlantRectangles) & ...
    usedPlantRectangles >= 1 & usedPlantRectangles <= size(rectangles, 1));
score(round(usedPlantRectangles)) = inf;
if all(~isfinite(score))
    score = outsideDistance + centerPenalty;
end
[~, rectIdx] = min(score);
end

function xy = appendRouteTransition(xy, nextPoint, prevIsTurnLayer, nextIsTurnLayer, field)
if isempty(xy)
    xy = nextPoint;
    return;
end
lastPoint = xy(end, :);
if norm(lastPoint - nextPoint) < 1e-9
    return;
end
% a straight connection is used whenever it keeps the transit clearance;
% otherwise the two points are joined by an axis-aligned connector
seg = lastPoint + linspace(0, 1, max(2, ceil(norm(nextPoint - lastPoint) / 3))).' .* (nextPoint - lastPoint);
directClear = minPlantClearanceForPolyline(seg, field.rectangles);
if (prevIsTurnLayer || nextIsTurnLayer) && segmentPlantHitCount(lastPoint, nextPoint, field.rectangles) == 0
    xy = appendUniquePoint(xy, nextPoint);
elseif directClear >= field.transitClearPx
    xy = appendUniquePoint(xy, nextPoint);
else
    xy = appendOrthogonalConnector(xy, nextPoint, field);
end
end

function xy = appendOrthogonalConnector(xy, nextPoint, field)
lastPoint = xy(end, :);
if norm(lastPoint - nextPoint) < 1e-9
    return;
end
if abs(lastPoint(1) - nextPoint(1)) > 1e-9 && abs(lastPoint(2) - nextPoint(2)) > 1e-9
    candidateA = [nextPoint(1), lastPoint(2)];
    candidateB = [lastPoint(1), nextPoint(2)];
    hitsA = segmentPlantHitCount(lastPoint, candidateA, field.rectangles) + ...
        segmentPlantHitCount(candidateA, nextPoint, field.rectangles);
    hitsB = segmentPlantHitCount(lastPoint, candidateB, field.rectangles) + ...
        segmentPlantHitCount(candidateB, nextPoint, field.rectangles);
    if hitsB < hitsA
        xy = appendUniquePoint(xy, candidateB);
    else
        xy = appendUniquePoint(xy, candidateA);
    end
end
xy = appendUniquePoint(xy, nextPoint);
end

function xy = appendUniquePoint(xy, point)
if isempty(xy) || norm(xy(end, :) - point) > 1e-9
    xy(end+1, :) = point; %#ok<AGROW>
end
end

function [xySmooth, serviceOps] = applyTransitCurvatureFillets(xy, serviceOps, field, opts)
% Round only high-clearance transit corners. Plant-row operation loops stay
% piecewise orthogonal so the hybrid turn-in-place mode still represents
% deliberate row-end reorientation near crop rows.
if size(xy, 1) < 3 || opts.transitCurvatureMaxMInv <= 0
    xySmooth = xy;
    return;
end

protected = serviceWaypointMask(size(xy, 1), serviceOps);
oldToNew = nan(size(xy, 1), 1);
xySmooth = xy(1, :);
oldToNew(1) = 1;
radiusPixelNominal = 1 / max(opts.transitCurvatureMaxMInv * opts.fullFarmMeterPerPixel, eps);

for i = 2:(size(xy, 1) - 1)
    if protected(i-1) || protected(i) || protected(i+1)
        xySmooth = appendUniquePoint(xySmooth, xy(i, :));
        oldToNew(i) = size(xySmooth, 1);
        continue;
    end

    arcPoints = transitFilletArc(xy(i-1, :), xy(i, :), xy(i+1, :), ...
        radiusPixelNominal, opts.transitArcSpacingPixel, field, opts.transitFilletMinClearancePixel);
    if isempty(arcPoints)
        xySmooth = appendUniquePoint(xySmooth, xy(i, :));
        oldToNew(i) = size(xySmooth, 1);
    else
        xySmooth = appendPointSequence(xySmooth, arcPoints);
        [~, nearestIdx] = min(vecnorm(xySmooth - xy(i, :), 2, 2));
        oldToNew(i) = nearestIdx;
    end
end

xySmooth = appendUniquePoint(xySmooth, xy(end, :));
oldToNew(end) = size(xySmooth, 1);
serviceOps = remapServiceOperationWaypointIndices(serviceOps, oldToNew);
end

function mask = serviceWaypointMask(n, serviceOps)
mask = false(n, 1);
if isempty(serviceOps)
    return;
end
for i = 1:numel(serviceOps)
    firstIdx = inf;
    lastIdx = -inf;
    fields = ["pass_start_waypoint_index", "pass_end_waypoint_index", "return_waypoint_index"];
    for f = fields
        if isfield(serviceOps, f) && isfinite(serviceOps(i).(f))
            firstIdx = min(firstIdx, serviceOps(i).(f));
            lastIdx = max(lastIdx, serviceOps(i).(f));
        end
    end
    if isfinite(firstIdx) && isfinite(lastIdx)
        lo = max(1, floor(firstIdx) - 1);
        hi = min(n, ceil(lastIdx) + 1);
        mask(lo:hi) = true;
    end
end
end

function arcPoints = transitFilletArc(prevPoint, cornerPoint, nextPoint, radiusPixelNominal, spacingPixel, field, minClearancePixel)
arcPoints = zeros(0, 2);
vIn = cornerPoint - prevPoint;
vOut = nextPoint - cornerPoint;
lenIn = norm(vIn);
lenOut = norm(vOut);
if lenIn < 1e-6 || lenOut < 1e-6
    return;
end
dIn = vIn / lenIn;
dOut = vOut / lenOut;
turnAngle = acos(max(-1, min(1, dot(dIn, dOut))));
if turnAngle < deg2rad(12) || abs(pi - turnAngle) < deg2rad(8)
    return;
end
turnSign = sign(dIn(1) * dOut(2) - dIn(2) * dOut(1));
if turnSign == 0
    return;
end

tangentDistance = radiusPixelNominal * tan(0.5 * turnAngle);
maxTangent = 0.42 * min(lenIn, lenOut);
if tangentDistance > maxTangent
    tangentDistance = maxTangent;
end
if tangentDistance < 1.5
    return;
end
radiusPixel = tangentDistance / max(tan(0.5 * turnAngle), eps);

pStart = cornerPoint - dIn * tangentDistance;
pEnd = cornerPoint + dOut * tangentDistance;
normalIn = turnSign * [-dIn(2), dIn(1)];
center = pStart + normalIn * radiusPixel;
if abs(norm(pEnd - center) - radiusPixel) > max(2.0, 0.15 * radiusPixel)
    return;
end

a0 = atan2(pStart(2) - center(2), pStart(1) - center(1));
a1 = atan2(pEnd(2) - center(2), pEnd(1) - center(1));
if turnSign > 0
    if a1 <= a0
        a1 = a1 + 2*pi;
    end
else
    if a1 >= a0
        a1 = a1 - 2*pi;
    end
end
n = max(4, ceil(abs(a1 - a0) * radiusPixel / max(spacingPixel, eps)));
theta = linspace(a0, a1, n).';
arcPoints = center + radiusPixel * [cos(theta), sin(theta)];
if segmentPlantHitCountPolyline(arcPoints, field.rectangles) > 0 || ...
        minPlantClearanceForPolyline(arcPoints, field.rectangles) < minClearancePixel
    arcPoints = zeros(0, 2);
end
end

function hitCount = segmentPlantHitCountPolyline(xy, rectangles)
hitCount = 0;
if size(xy, 1) < 2
    return;
end
for i = 1:(size(xy, 1) - 1)
    hitCount = hitCount + segmentPlantHitCount(xy(i, :), xy(i+1, :), rectangles);
end
end

function minClearance = minPlantClearanceForPolyline(xy, rectangles)
minClearance = inf;
if isempty(xy)
    return;
end
for i = 1:size(rectangles, 1)
    rect = rectangles(i, :);
    xmin = rect(1);
    ymin = rect(2);
    xmax = rect(1) + rect(3);
    ymax = rect(2) + rect(4);
    inside = xy(:,1) > xmin & xy(:,1) < xmax & xy(:,2) > ymin & xy(:,2) < ymax;
    dx = max([xmin - xy(:,1), zeros(size(xy, 1), 1), xy(:,1) - xmax], [], 2);
    dy = max([ymin - xy(:,2), zeros(size(xy, 1), 1), xy(:,2) - ymax], [], 2);
    d = hypot(dx, dy);
    d(inside) = 0;
    minClearance = min(minClearance, min(d));
end
end

function xy = appendPointSequence(xy, points)
for i = 1:size(points, 1)
    xy = appendUniquePoint(xy, points(i, :));
end
end

function serviceOps = remapServiceOperationWaypointIndices(serviceOps, oldToNew)
if isempty(serviceOps)
    return;
end
fields = ["pass_start_waypoint_index", "pass_end_waypoint_index", "return_waypoint_index"];
for i = 1:numel(serviceOps)
    for f = fields
        if isfield(serviceOps, f) && isfinite(serviceOps(i).(f))
            oldIdx = round(serviceOps(i).(f));
            if oldIdx >= 1 && oldIdx <= numel(oldToNew) && isfinite(oldToNew(oldIdx))
                serviceOps(i).(f) = oldToNew(oldIdx);
            end
        end
    end
end
end

function xy = projectPointsOutsidePlantInteriors(xy, rectangles, clearancePixel)
for pass = 1:8
    moved = false(size(xy, 1), 1);
    for i = 1:size(rectangles, 1)
        rect = rectangles(i, :);
        xmin = rect(1) - clearancePixel;
        ymin = rect(2) - clearancePixel;
        xmax = rect(1) + rect(3) + clearancePixel;
        ymax = rect(2) + rect(4) + clearancePixel;
        inside = xy(:,1) > xmin & xy(:,1) < xmax & xy(:,2) > ymin & xy(:,2) < ymax;
        idx = find(inside);
        for k = idx(:).'
            distances = [xy(k,1) - xmin, xmax - xy(k,1), xy(k,2) - ymin, ymax - xy(k,2)];
            [~, side] = min(distances);
            switch side
                case 1
                    xy(k,1) = xmin - clearancePixel;
                case 2
                    xy(k,1) = xmax + clearancePixel;
                case 3
                    xy(k,2) = ymin - clearancePixel;
                case 4
                    xy(k,2) = ymax + clearancePixel;
            end
            moved(k) = true;
        end
    end
    if ~any(moved)
        break;
    end
end
end

function hitCount = segmentPlantHitCount(a, b, rectangles)
segmentLength = norm(b - a);
n = max(2, ceil(segmentLength / 4));
t = linspace(0, 1, n).';
xy = a + t .* (b - a);
hitCount = plantInteriorHitCount(xy, rectangles);
end

function hitCount = plantInteriorHitCount(xy, rectangles)
hit = false(size(xy, 1), 1);
for i = 1:size(rectangles, 1)
    rect = rectangles(i, :);
    xmin = rect(1);
    ymin = rect(2);
    xmax = rect(1) + rect(3);
    ymax = rect(2) + rect(4);
    hit = hit | (xy(:,1) > xmin & xy(:,1) < xmax & xy(:,2) > ymin & xy(:,2) < ymax);
end
hitCount = nnz(hit);
end

function xy = removeShortCorridorSteps(xy, minStepPixel)
if size(xy, 1) <= 2
    return;
end
keep = true(size(xy, 1), 1);
for i = 2:(size(xy, 1)-1)
    if norm(xy(i, :) - xy(i-1, :)) < minStepPixel && norm(xy(i+1, :) - xy(i, :)) < minStepPixel
        keep(i) = false;
    end
end
xy = xy(keep, :);
end

function rows = appendLayerRow(rows, waypointIndex, nodeId, layer, role, xy)
rows(end+1,:) = {waypointIndex, double(nodeId), string(layer), string(role), xy(1), xy(2)}; %#ok<AGROW>
end

function T = layerRowsToTable(rows)
if isempty(rows)
    T = cell2table(cell(0, 6), 'VariableNames', {'waypoint_index','node_id','layer','role','x_img','y_img'});
else
    T = cell2table(rows, 'VariableNames', {'waypoint_index','node_id','layer','role','x_img','y_img'});
end
end

function orientation = graphEdgeOrientation(a, b, rows)
[ia, ja] = graphNodeSubscripts(a, rows);
[ib, jb] = graphNodeSubscripts(b, rows);
if ia == ib
    orientation = "horizontal";
elseif ja == jb
    orientation = "vertical";
else
    orientation = "diagonal";
end
end

function [rowIdx, colIdx] = graphNodeSubscripts(node, rows)
rowIdx = mod(node - 1, rows) + 1;
colIdx = floor((node - 1) / rows) + 1;
end

function y = corridorRowLaneY(rowIdx, field)
[rowTop, rowBottom, ~, ~, medianRowGap, ~] = plantGridExtents(field);
plantRow = ceil(rowIdx / 2);
if mod(rowIdx, 2) == 1
    if plantRow == 1
        y = max(5, rowTop(1) - 0.5 * medianRowGap);
    else
        y = 0.5 * (rowBottom(plantRow - 1) + rowTop(plantRow));
    end
else
    if plantRow == numel(rowTop)
        y = min(size(field.image, 1) - 5, rowBottom(end) + 0.5 * medianRowGap);
    else
        y = 0.5 * (rowBottom(plantRow) + rowTop(plantRow + 1));
    end
end
end

function x = corridorColumnLaneX(colIdx, field)
[~, ~, colLeft, colRight, ~, medianColGap] = plantGridExtents(field);
plantCol = ceil(colIdx / 2);
if mod(colIdx, 2) == 1
    if plantCol == 1
        x = max(5, colLeft(1) - 0.5 * medianColGap);
    else
        x = 0.5 * (colRight(plantCol - 1) + colLeft(plantCol));
    end
else
    if plantCol == numel(colLeft)
        x = min(size(field.image, 2) - 5, colRight(end) + 0.5 * medianColGap);
    else
        x = 0.5 * (colRight(plantCol) + colLeft(plantCol + 1));
    end
end
end

function [rowTop, rowBottom, colLeft, colRight, medianRowGap, medianColGap] = plantGridExtents(field)
numPlantRows = field.rows / 2;
numPlantCols = field.cols / 2;
rectangles = field.rectangles;
rowTop = inf(numPlantRows, 1);
rowBottom = -inf(numPlantRows, 1);
colLeft = inf(numPlantCols, 1);
colRight = -inf(numPlantCols, 1);

for plantCol = 1:numPlantCols
    for plantRow = 1:numPlantRows
        idx = (plantCol - 1) * numPlantRows + plantRow;
        rect = rectangles(idx, :);
        xmin = rect(1);
        xmax = rect(1) + rect(3);
        ymin = rect(2);
        ymax = rect(2) + rect(4);
        rowTop(plantRow) = min(rowTop(plantRow), ymin);
        rowBottom(plantRow) = max(rowBottom(plantRow), ymax);
        colLeft(plantCol) = min(colLeft(plantCol), xmin);
        colRight(plantCol) = max(colRight(plantCol), xmax);
    end
end

rowGaps = rowTop(2:end) - rowBottom(1:end-1);
colGaps = colLeft(2:end) - colRight(1:end-1);
medianRowGap = median(rowGaps(rowGaps > 0), "omitnan");
medianColGap = median(colGaps(colGaps > 0), "omitnan");
if ~isfinite(medianRowGap)
    medianRowGap = 50;
end
if ~isfinite(medianColGap)
    medianColGap = 10;
end
end
