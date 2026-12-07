function T = summarizeBenchmark(cfg, R, file)
%SUMMARIZEBENCHMARK Aggregate the paired Monte Carlo metrics per controller
% (all maneuvers), per maneuver, and per robot profile.
F = @(name) squeeze(R.M(:, :, :, strcmp(R.fields, name)));    % draws x maneuvers x ctrl
maxEy = F('maxEy'); rmsEy = F('rmsEy'); sat = F('satFrac'); tm = F('time');
curv = F('rmsCurvErr'); done = F('completed'); out = F('outsideCertFrac'); solve = F('meanSolveMs');
solveMax = F('maxSolveMs'); proj = F('projFrac');
outT = nan(size(maxEy)); rais = outT;
if any(strcmp(R.fields, 'outsideTrueFrac')), outT = F('outsideTrueFrac'); rais = F('raisedFrac'); end
lvA = nan(size(maxEy)); bdA = lvA; nBd = zeros(size(maxEy));
if any(strcmp(R.fields, 'levelAboveFrac')), lvA = F('levelAboveFrac'); bdA = F('boundAboveFrac'); nBd = F('nBound'); end
solveWarm = nan(size(maxEy));
if any(strcmp(R.fields, 'maxSolveWarmMs')), solveWarm = F('maxSolveWarmMs'); end
nC = numel(R.names); rows = {};
scopes = [{'all'}, R.maneuvers, {'slow robot', 'fast robot'}];
for sc = 1:numel(scopes)
    if sc == 1, sel = true(size(maxEy, 1), size(maxEy, 2));
    elseif sc <= 1 + numel(R.maneuvers)
        sel = false(size(maxEy, 1), size(maxEy, 2)); sel(:, sc - 1) = true;
    else
        isFast = R.cruise > mean(cfg.farm.cruise);
        if sc == numel(scopes), pick = isFast; else, pick = ~isFast; end
        sel = repmat(pick, 1, size(maxEy, 2));
    end
    for c = 1:nC
        g = @(A) reshape(A(:, :, c), [], 1);
        idx = sel(:);
        x = g(maxEy); x = x(idx); r = g(rmsEy); r = r(idx);
        s = g(sat); s = s(idx); t = g(tm); t = t(idx); kc = g(curv); kc = kc(idx);
        dn = g(done); dn = dn(idx); oc = g(out); oc = oc(idx);
        sv = g(solve); sv = sv(idx); sm = g(solveMax); sm = sm(idx); pj = g(proj); pj = pj(idx);
        ot = g(outT); ot = ot(idx); ra = g(rais); ra = ra(idx); sw = g(solveWarm); sw = sw(idx);
        la = g(lvA); la = la(idx); ba = g(bdA); ba = ba(idx); nb = g(nBd); nb = nb(idx);
        rows(end+1, :) = {scopes{sc}, R.names{c}, numel(x), mean(r), median(x), prctileLocal(x, 95), max(x), ...
            mean(x > cfg.mpc.eyMax), mean(s), mean(kc), mean(t), mean(dn), mean(oc), mean(pj), mean(sv), max(sm), ...
            mean(ot), max(ot), mean(ra), max(sw), mean(la), nnz(la > 0), sum(nb), sum(ba(nb > 0) .* nb(nb > 0))}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'scope', 'controller', 'n_runs', 'mean_rms_ey', 'median_max_ey', ...
    'p95_max_ey', 'worst_max_ey', 'corridor_violation_rate', 'mean_saturation_fraction', ...
    'mean_rms_curvature_error', 'mean_time_s', 'completion_rate', 'outside_certified_fraction', ...
    'projection_fraction', 'mean_solve_ms', 'max_solve_ms', ...
    'outside_true_fraction', 'worst_outside_true_fraction', 'raised_fraction', 'max_solve_warm_ms', ...
    'level_above_true_fraction', 'runs_with_level_above_true', 'valid_bounds', 'bounds_above_true'});
if nargin > 2 && ~isempty(file), writetable(T, file); end
end

function q = prctileLocal(x, p)
x = sort(x(isfinite(x)));
q = x(max(1, min(numel(x), ceil(p/100 * numel(x)))));
end
