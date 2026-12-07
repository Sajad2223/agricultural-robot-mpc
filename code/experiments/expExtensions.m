function X = expExtensions(cfg, D, mix, soft)
%EXPEXTENSIONS Ablation of the envelope uses, soil outside the identified
% family, and paired statistics for the main comparison.
%   mix, soft  results of expBenchmark for {'pp','mpc','mpc_mu'}
% Writes benchmark_ablation.csv, benchmark_outside.csv and paired_stats.csv.
fprintf('[4/8] Ablation, soil outside the identified family, paired statistics\n');
ab = expBenchmark(cfg, D, cfg.exp.ablation, cfg.exp.mcSoftDraws, 'benchmark_ablation', 'soft');
Tab = summarizeBenchmark(cfg, ab, fullfile(cfg.paths.tables, 'benchmark_ablation.csv'));
out = expBenchmark(cfg, D, {'pp', 'mpc', 'mpc_mu'}, cfg.exp.mcSoftDraws, 'benchmark_outside', 'outside');
Tout = summarizeBenchmark(cfg, out, fullfile(cfg.paths.tables, 'benchmark_outside.csv'));
show = [1 2 4:9 11 13];
disp('ablation, soft soil'); disp(Tab(ismember(Tab.scope, {'all', 'fast robot'}), show));
disp('soil outside the identified family'); disp(Tout(ismember(Tout.scope, {'all', 'fast robot'}), show));

sets = {mix, soft, ab, out}; tags = {'mixed', 'soft', 'soft', 'outside'};
rows = {};
for s = 1:numel(sets)
    R = sets{s};
    for f = {'maxEy', 'satFrac', 'time'}
        st = pairedStats(R, 'mpc', 'mpc_mu', f{1});
        rows(end+1, :) = {tags{s}, f{1}, st.n, st.fracLower, st.medianDiff, st.p}; %#ok<AGROW>
    end
end
Tst = cell2table(rows, 'VariableNames', {'soil', 'metric', 'pairs', 'frac_mu_lower', ...
    'median_diff_mu_minus_mpc', 'p_signed_rank'});
Tst = unique(Tst, 'rows', 'stable');
writetable(Tst, fullfile(cfg.paths.tables, 'paired_stats.csv'));
disp('paired statistics, margin-aware minus nominal MPC'); disp(Tst);
X = struct('ablation', ab, 'outside', out, 'stats', Tst);
end
