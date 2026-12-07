function routes = buildMissionRoutes(cfg, field, plan)
%BUILDMISSIONROUTES Two-layer waypoint routes (pixels) for both robots.
f = cfg.farm; px = field.m2px;
opts = struct('plantClearancePixel', 0.3*px, ...
    'serviceLaneClearancePixel', f.laneClearance*px, ...
    'turnHeadlandClearancePixel', f.headClearance*px, ...
    'serviceDwellTimeS', cfg.hyb.dwell, 'transitCurvatureMaxMInv', 0, ...
    'fullFarmMeterPerPixel', 1/px, 'targetRectOfNode', plan.rectOfNode);
field.laneClearPx = f.laneClearance * px;
field.headShiftPx = f.headClearance * px;
field.transitClearPx = f.transitClearance * px;
for q = 1:2
    [xy, ops, layers] = buildTwoLayerRoute(plan.robot(q).nodes, field, ...
        plan.robot(q).targetNodes, opts);
    routes(q) = struct('xyPx', xy, 'ops', ops, 'layers', layers); %#ok<AGROW>
end
end
