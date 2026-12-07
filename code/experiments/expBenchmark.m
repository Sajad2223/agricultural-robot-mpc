function R = expBenchmark(cfg, D, names, nDraws, tag, soil)
%EXPBENCHMARK Paired Monte Carlo study on the benchmark maneuvers.
%   Every controller in `names` sees the same plant, soil field, initial
%   pose and noise sequence in each draw.
if nargin < 6, soil = 'mixed'; end
B = benchmarkPaths(cfg); nB = numel(B); nC = numel(names);
fields = {'rmsEy','maxEy','p95Ey','rmsEpsi','time','satFrac','rateFrac','meanSpeed', ...
    'rmsCurvErr','corridorViolFrac','outsideCertFrac','projFrac','meanSolveMs','maxSolveMs','completed', ...
    'outsideTrueFrac','raisedFrac','maxSolveWarmMs','levelAboveFrac','boundAboveFrac','nBound'};
M = zeros(nDraws, nB, nC, numel(fields));
bank = D.bank; map = D.map; tauS = D.tauS;
parfor k = 1:nDraws
    d = drawBenchmark(cfg, B, k, soil);
    Mk = zeros(nB, nC, numel(fields));
    for c = 1:nC
        ctrl = makeController(cfg, names{c}, map, tauS);
        for b = 1:nB
            m = runBenchmarkCase(cfg, B, b, ctrl, bank, map, d);
            for f = 1:numel(fields), Mk(b, c, f) = m.(fields{f}); end
        end
    end
    M(k, :, :, :) = Mk;
end
R = struct('names', {names}, 'maneuvers', {{B.name}}, 'fields', {fields}, 'M', M, ...
    'nDraws', nDraws, 'soil', soil);
cr = zeros(nDraws, 1);
for k = 1:nDraws, cr(k) = cfg.farm.cruise(1 + mod(k, 2)); end
R.cruise = cr;
saveStruct(fullfile(cfg.paths.data, [tag '.mat']), R);
end
