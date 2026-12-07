function X = expTradeoff(cfg, D, fam)
%EXPTRADEOFF Cost of the certificate: time on benign soil against
% robustness on soft soil and outside the identified family, for the
% certified family and for the static-formula family, both with the same
% online selection.
%   Certified family: margin threshold swept for every level
%   (cfg.exp.tradeThresholds).  Formula family: every speed cap scaled
%   (cfg.exp.tradeScales).  The design points 'mpc_ad' and 'mpc_fxad' and
%   the fixed envelope 'mpc_mu' are included for reference.
%   Soils: gradient (benign, inside the slope bound), soft, outside.
% Writes tradeoff.csv; saves tradeoff_<soil>.mat.
fprintf('[6/8] Trade-off between time and robustness\n');
D.map.fam = fam.env;
nT = arrayfun(@(t) sprintf('mpc_adT%03d', round(100*t)), cfg.exp.tradeThresholds, 'UniformOutput', false);
nS = arrayfun(@(s) sprintf('mpc_fxadS%03d', round(100*s)), cfg.exp.tradeScales, 'UniformOutput', false);
names = [nT, nS, {'mpc_ad', 'mpc_fxad', 'mpc_mu'}];
knob = [cfg.exp.tradeThresholds, cfg.exp.tradeScales, NaN, 1, NaN];
family = [repmat({'certified'}, 1, numel(nT)), repmat({'formula'}, 1, numel(nS)), ...
    {'certified (design)', 'formula (design)', 'fixed envelope'}];
soils = {'gradient', 'soft', 'outside'};
col = @(T, name) T.(name)(strcmp(T.scope, 'all'));
tab = table(names.', family.', knob.', 'VariableNames', {'controller', 'family', 'knob'});
X = struct();
for s = 1:numel(soils)
    R = expBenchmark(cfg, D, names, cfg.exp.paretoDraws, ['tradeoff_' soils{s}], soils{s});
    T = summarizeBenchmark(cfg, R, '');
    assert(isequal(T.controller(strcmp(T.scope, 'all')), names.'), 'Controller order changed.');
    tab.(['time_' soils{s}]) = col(T, 'mean_time_s');
    tab.(['p95_' soils{s}]) = col(T, 'p95_max_ey');
    tab.(['worst_' soils{s}]) = col(T, 'worst_max_ey');
    tab.(['sat_' soils{s}]) = col(T, 'mean_saturation_fraction');
    X.(soils{s}) = R;
    fprintf('      %s done\n', soils{s});
end
writetable(tab, fullfile(cfg.paths.tables, 'tradeoff.csv'));
disp(tab(:, {'controller', 'knob', 'time_gradient', 'worst_gradient', 'sat_soft', 'worst_soft', 'sat_outside', 'worst_outside'}));
X.table = tab;
end
