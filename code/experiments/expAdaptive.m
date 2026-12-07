function X = expAdaptive(cfg, D, fam)
%EXPADAPTIVE Online selection of the envelope level on the benchmark
% maneuvers, against the baselines and the oracle.
%   D    level-0 design from expIdentification
%   fam  envelope family from familyDesign (built here when omitted)
% Controllers: nominal MPC, fixed worst-case envelope ('mpc_mu'), worst-case
% static formula ('mpc_fx'), oracle ('mpc_or'), proposed online selection
% ('mpc_ad') and the static-formula family with the same selection
% ('mpc_fxad').
% Soils: firm, gradient (inside the slope bound), mixed (steep patches),
% soft, step (abrupt), scatter (independent turning field), outside the
% family, and soft / gradient soil with a yaw disturbance in the turns.
% Writes adaptive_<soil>.csv, adaptive_summary.csv and adaptive_paired.csv
% (paired comparison of 'mpc_ad' against 'mpc_mu' and 'mpc_fxad').
fprintf('[5/8] Online level selection\n');
if nargin < 3 || isempty(fam), fam = familyDesign(cfg, D); end
D.map.fam = fam.env;
names = {'mpc', 'mpc_mu', 'mpc_fx', 'mpc_or', 'mpc_ad', 'mpc_fxad'};
soils = {'firm', 'gradient', 'mixed', 'soft', 'step', 'scatter', 'outside', 'soft+kick', 'gradient+kick'};
S = cell(0, 1); X = struct(); rows = {};
for s = 1:numel(soils)
    tag = strrep(soils{s}, '+', '_');
    R = expBenchmark(cfg, D, names, cfg.exp.mcSoftDraws, ['adaptive_' tag], soils{s});
    T = summarizeBenchmark(cfg, R, fullfile(cfg.paths.tables, ['adaptive_' tag '.csv']));
    T = T(ismember(T.scope, {'all', 'fast robot'}), :);
    T = addvars(T, repmat(soils(s), height(T), 1), 'Before', 1, 'NewVariableNames', 'soil');
    S{end+1, 1} = T(:, {'soil', 'scope', 'controller', 'n_runs', 'mean_time_s', 'p95_max_ey', 'worst_max_ey', ...
        'corridor_violation_rate', 'mean_saturation_fraction', 'outside_true_fraction', ...
        'worst_outside_true_fraction', 'raised_fraction', 'level_above_true_fraction', ...
        'runs_with_level_above_true', 'valid_bounds', 'bounds_above_true'}); %#ok<AGROW>
    X.(tag) = R;
    for other = {'mpc_mu', 'mpc_fxad'}
        for fld = {'time', 'maxEy', 'satFrac'}
            st = pairedStats(R, other{1}, 'mpc_ad', fld{1});
            rows(end+1, :) = {soils{s}, other{1}, fld{1}, st.n, st.fracLower, st.medianDiff, st.p}; %#ok<AGROW>
        end
    end
    fprintf('      %s done\n', soils{s});
end
Tsum = vertcat(S{:});
writetable(Tsum, fullfile(cfg.paths.tables, 'adaptive_summary.csv'));
disp(Tsum(strcmp(Tsum.scope, 'all'), [1 3 5:16]));
X.summary = Tsum;
X.paired = cell2table(rows, 'VariableNames', {'soil', 'against', 'metric', 'pairs', 'frac_proposed_lower', ...
    'median_diff_proposed_minus_other', 'p_signed_rank'});
writetable(X.paired, fullfile(cfg.paths.tables, 'adaptive_paired.csv'));
end
