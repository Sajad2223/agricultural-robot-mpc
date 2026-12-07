function run_all(mode)
%RUN_ALL Reproduce every result, table and figure of the manuscript.
%   run_all('paper')   full study (about 27 minutes on a 12-core laptop)
%   run_all('fast')    reduced sizes, same code path (about 6 minutes)
%
% Pipeline (each stage saves to results/<mode>/data and /tables)
%   1. offline design: FRD experiments -> local models -> scheduled PI
%      servo -> mu-margin map -> certified envelope -> envelope validation,
%      then the nested envelope family (full and traction-only levels)
%   2. paired Monte Carlo on four maneuvers, mixed soil and soft soil
%   3. conservatism of the fixed envelope: margin-threshold sweep vs.
%      uniform tightening
%   4. ablation of the envelope uses, soil outside the identified family,
%      and paired statistics
%   5. online level selection against the baselines and the oracle on nine
%      soil scenarios
%   6. trade-off between time and robustness, certified vs. formula family
%   7. full-farm two-robot coverage missions (nominal, mixed, soft soil)
%   8. figures (make_figures) and the numbers quoted in the manuscript
if nargin < 1, mode = 'paper'; end
addpath(genpath(fileparts(mfilename('fullpath'))));
cfg = covConfig(mode);
rng(cfg.seed);
tAll = tic;
if isempty(gcp('nocreate')), parpool('Processes'); end
main = {'pp', 'mpc', 'mpc_mu'};

D = expIdentification(cfg);
fam = familyDesign(cfg, D);
D.map.fam = fam.env;

fprintf('[2/8] Paired Monte Carlo on benchmark maneuvers\n');
mc = expBenchmark(cfg, D, main, cfg.exp.mcDraws, 'benchmark_mixed', 'mixed');
Tmix = summarizeBenchmark(cfg, mc, fullfile(cfg.paths.tables, 'benchmark_mixed.csv'));
ms = expBenchmark(cfg, D, main, cfg.exp.mcSoftDraws, 'benchmark_soft', 'soft');
Tsoft = summarizeBenchmark(cfg, ms, fullfile(cfg.paths.tables, 'benchmark_soft.csv'));
show = [1 2 4:9 11];
disp('mixed soil'); disp(Tmix(ismember(Tmix.scope, {'all', 'slow robot', 'fast robot'}), show));
disp('soft soil');  disp(Tsoft(ismember(Tsoft.scope, {'all', 'slow robot', 'fast robot'}), show));

fprintf('[3/8] Conservatism study (fixed envelope)\n');
namesT = arrayfun(@(t) sprintf('mpc_m%d', round(100*t)), cfg.exp.paretoThresholds, 'UniformOutput', false);
namesS = arrayfun(@(s) sprintf('mpc_s%d', round(100*s)), cfg.exp.paretoScales, 'UniformOutput', false);
pa = expBenchmark(cfg, D, [namesT, namesS], cfg.exp.paretoDraws, 'benchmark_pareto', 'soft');
Tpa = summarizeBenchmark(cfg, pa, fullfile(cfg.paths.tables, 'benchmark_pareto.csv'));
disp(Tpa(strcmp(Tpa.scope, 'fast robot'), show));

expExtensions(cfg, D, mc, ms);
expAdaptive(cfg, D, fam);
expTradeoff(cfg, D, fam);

farm = expFarm(cfg, D);
[Trob, Tcond] = summarizeFarm(cfg, farm);
disp(Trob(:, [1:9 11 12 14 15 20])); disp(Tcond(:, [1:12 16:18]));
r = farm.resNear;
fprintf('allocation, nominal run, proposed controller: nearest %.1f min, min-max %.1f min\n', ...
    r.Tcov/60, farm.res{1, 3}.Tcov/60);

fprintf('[8/8] Figures\n');
if exist('make_figures', 'file') == 2, make_figures(mode); end
fprintf('Done in %.1f min. Tables: %s\n', toc(tAll)/60, cfg.paths.tables);
end
