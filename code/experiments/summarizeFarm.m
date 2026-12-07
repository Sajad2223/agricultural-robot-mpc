function [Trob, Tcond] = summarizeFarm(cfg, R)
%SUMMARIZEFARM Tables for the full-farm study.
%   Trob   nominal run, one row per controller and robot
%   Tcond  one row per controller and soil condition (nominal / mixed /
%          soft), aggregated over the paired draws and both robots
nC = numel(R.names);
rows = {};
for c = 1:nC
    r = R.res{1, c};
    for q = 1:2
        m = r.robot(q).metrics;
        rows(end+1, :) = {R.names{c}, q, m.nTargets, m.time/60, r.Tcov/60, m.rmsEy, m.maxEy, m.rmsEpsi, ...
            m.satFrac, m.rateFrac, m.minClearance, m.plantHits, m.meanSpeed, m.pathTime/60, ...
            m.plannedPathTime/60, m.stopTurnTime/60, m.outsideCertFrac, m.meanSolveMs, m.maxSolveMs, ...
            r.minRobotDistance, m.outsideTrueFrac, m.raisedFrac, m.maxSolveWarmMs, m.maxEyAfterStart}; %#ok<AGROW>
    end
end
Trob = cell2table(rows, 'VariableNames', {'controller', 'robot', 'targets_completed', 'mission_time_min', ...
    'coverage_time_min', 'rms_ey_m', 'max_ey_m', 'rms_epsi_rad', 'saturation_fraction', 'rate_limit_fraction', ...
    'min_clearance_m', 'plant_interior_samples', 'mean_speed_mps', 'path_time_min', 'planned_path_time_min', ...
    'stop_turn_time_min', 'outside_certified_fraction', 'mean_solve_ms', 'max_solve_ms', 'min_robot_distance_m', ...
    'outside_true_fraction', 'raised_fraction', 'max_solve_warm_ms', 'max_ey_after_start_m'});
writetable(Trob, fullfile(cfg.paths.tables, 'farm_nominal.csv'));

rows = {};
conds = ["nominal", "mixed", "soft"];
for s = 1:numel(conds)
    idx = find(R.soil == conds(s)); nD = numel(idx);
    for c = 1:nC
        Tcov = zeros(nD, 1); rms = zeros(nD, 2); mx = rms; sat = rms; clr = rms; hits = rms; done = rms;
        over = rms; sep = zeros(nD, 1); rate = rms; r2time = zeros(nD, 1); outT = rms; rais = rms; mxA = rms; lvA = rms; nBd = rms; nBa = rms;
        for a = 1:nD
            r = R.res{idx(a), c}; Tcov(a) = r.Tcov / 60; sep(a) = r.minRobotDistance;
            r2time(a) = r.missionTime(2) / 60;
            for q = 1:2
                m = r.robot(q).metrics;
                rms(a, q) = m.rmsEy; mx(a, q) = m.maxEy; sat(a, q) = m.satFrac; rate(a, q) = m.rateFrac;
                clr(a, q) = m.minClearance; hits(a, q) = m.plantHits; done(a, q) = m.nTargets == m.nAssigned;
                over(a, q) = 100 * (m.pathTime - m.plannedPathTime) / m.plannedPathTime;
                outT(a, q) = m.outsideTrueFrac; rais(a, q) = m.raisedFrac; mxA(a, q) = m.maxEyAfterStart;
                lvA(a, q) = m.levelAboveFrac; nBd(a, q) = m.nBound; nBa(a, q) = m.nBound * max(m.boundAboveFrac, 0);
            end
        end
        rows(end+1, :) = {char(conds(s)), R.names{c}, nD, mean(Tcov), max(Tcov), mean(r2time), ...
            mean(rms(:)), mean(mx(:)), max(mx(:)), mean(max(mx, [], 2) > cfg.mpc.eyMax), ...
            mean(sat(:,1)), mean(sat(:,2)), min(clr(:)), sum(hits(:)), mean(done(:)), ...
            mean(over(:,1)), mean(over(:,2)), max(over(:)), min(sep), mean(outT(:)), max(outT(:)), mean(rais(:, 2)), max(mxA(:)), mean(lvA(:)), sum(nBd(:)), sum(nBa(:), 'omitnan')}; %#ok<AGROW>
    end
end
Tcond = cell2table(rows, 'VariableNames', {'soil', 'controller', 'draws', 'mean_coverage_time_min', ...
    'worst_coverage_time_min', 'mean_robot2_time_min', 'mean_rms_ey_m', 'mean_max_ey_m', 'worst_max_ey_m', ...
    'corridor_violation_rate', 'saturation_fraction_r1', 'saturation_fraction_r2', 'min_clearance_m', ...
    'plant_interior_samples', 'completion_rate', 'path_time_overrun_pct_r1', 'path_time_overrun_pct_r2', ...
    'worst_path_time_overrun_pct', 'min_robot_distance_m', 'outside_true_fraction', ...
    'worst_outside_true_fraction', 'raised_fraction_r2', 'worst_max_ey_after_start_m', ...
    'level_above_true_fraction', 'valid_bounds', 'bounds_above_true'});
writetable(Tcond, fullfile(cfg.paths.tables, 'farm_conditions.csv'));
end
