function B = benchmarkPaths(cfg)
%BENCHMARKPATHS Four agricultural maneuvers used in the Monte Carlo study.
ds = cfg.farm.ds; R = 1.0;
B(1).name = 'headland U-turn';
B(1).path = pathFromPrimitives([0 0], 0, [6 0; pi*R 1/R; 6 0], ds);
B(2).name = 'row-to-row transition';
th = acos(1 - 3.0/(2*1.6));                       % 3 m lateral shift, 1.6 m arcs
B(2).path = pathFromPrimitives([0 0], 0, [5 0; 1.6*th 1/1.6; 1.6*th -1/1.6; 5 0], ds);
B(3).name = 'transit corner';
B(3).path = pathFromPrimitives([0 0], 0, [6 0; 0.5*pi*R 1/R; 6 0], ds);
B(4).name = 'curved row';
lam = 7.0; A = 0.7; len = 18;
kap = @(s) -A*(2*pi/lam)^2 * sin(2*pi*s/lam) .* (s > 2 & s < len - 2);
B(4).path = pathFromCurvature([0 0], 0, kap, len, ds);
end
