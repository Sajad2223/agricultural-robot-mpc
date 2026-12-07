function m = runBenchmarkCase(cfg, B, b, ctrl, bank, map, d)
%RUNBENCHMARKCASE One maneuver, one controller, one uncertainty draw.
path = speedProfile(cfg, B(b).path, d.cruise, ctrl.envProfile, true);
legs = struct('path', path, 'dwell', 0, 'target', 0, 'isLoop', false);
x0 = [path.x(1) - d.offset*sin(path.psi(1)); path.y(1) + d.offset*cos(path.psi(1)); ...
      path.psi(1) + d.headErr];
out = simulateRoute(cfg, legs, ctrl, bank, d.P, d.terrain{b}, map, ...
    struct('seed', d.seed + b, 'maxTime', 240, 'x0', x0, 'metricStart', cfg.exp.metricStart, 'kick', d.kick));
m = out.metrics;
end
