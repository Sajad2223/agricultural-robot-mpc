function m = runMetrics(cfg, L, completed, map, sStart)
%RUNMETRICS Scalar metrics of one closed-loop run (path-mode samples whose
% arc length is at least sStart; time and path time use the whole run).
if nargin < 5, sStart = 0; end
pmAll = L.mode == 1 & isfinite(L.ey);
pm = pmAll & L.sPath >= sStart;
ey = L.ey(pm); ep = L.epsi(pm);
m.completed = completed;
m.time = L.t(end);
m.rmsEy = sqrt(mean(ey.^2));
m.maxEy = max(abs(ey));
% largest error away from leg starts (a leg starts after a stop and a turn
% in place, which leave a position and heading offset)
m.maxEyAfterStart = max([0; abs(L.ey(pm & L.sPath >= cfg.exp.legStartDist))]);
m.p95Ey = localPrctile(abs(ey), 95);
m.rmsEpsi = sqrt(mean(ep.^2));
m.corridorViolFrac = mean(abs(ey) > cfg.mpc.eyMax);
m.satFrac = mean(L.satFrac(pm));
m.rateFrac = mean(L.rateFrac(pm));
m.meanSpeed = mean(L.v(pm));
% realized-curvature error |r - kappa_cmd v| / v on moving samples
mv = pm & L.v > 0.1;
m.rmsCurvErr = sqrt(mean(((L.r(mv) - L.kCmd(mv).*L.v(mv)) ./ L.v(mv)).^2));
m.outsideCertFrac = mean(L.margin(pm) < map.threshold - 1e-6);
m.minMargin = min(L.margin(pm));
m.projFrac = mean(L.projected(pm));
% commands above the certified cap of the TRUE vehicle and soil, and share
% of samples on a level above 0 (both need the envelope family in map.fam)
m.outsideTrueFrac = NaN; m.raisedFrac = NaN;
if isfield(map, 'fam') && isfield(L, 'levelTrue')
    m.outsideTrueFrac = mean(L.vCmd(pm) > envCap(map.fam, L.kCmd(pm), L.levelTrue(pm)) + 1e-6);
    m.raisedFrac = mean(L.level(pm) > 0);
end
% Direct tests of the online selection (need the logs of an adaptive run):
%   levelAboveFrac  share of path samples with a selected level above the
%                   level of the true vehicle and soil (either channel)
%   boundAboveFrac  share of valid gain-ratio bounds that exceed the true
%                   ratio at every point of the last cfg.est.dDetect metres
%                   (the bound assumption of the selection rule), nBound = their number
m.levelAboveFrac = NaN; m.boundAboveFrac = NaN; m.nBound = 0;
if isfield(map, 'fam') && isfield(L, 'eta')
    nL = size(map.fam.etaMin, 2);
    hi = mod(L.level, nL) > mod(L.levelTrue, nL) | floor(L.level / nL) > floor(L.levelTrue / nL);
    m.levelAboveFrac = mean(hi(pmAll));
    if any(L.estValid(:))
        n = numel(L.t); posB = [0; cumsum(L.v(1:end-1)) * cfg.Tmpc]; nV = 0; nA = 0;
        for c = 1:2
            i0 = 1;
            for j = 1:n-1
                if ~L.estValid(j, c) || L.mode(j) ~= 1 || L.mode(j+1) ~= 1, continue; end
                while posB(j+1) - posB(i0) > cfg.est.dDetect, i0 = i0 + 1; end
                nV = nV + 1; nA = nA + (L.lcb(j, c) > max(L.eta(i0:j+1, c)) + 1e-9);
            end
        end
        m.boundAboveFrac = nA / max(nV, 1); m.nBound = nV;
    end
end
st = L.solveTime(pm);
m.meanSolveMs = 1e3 * mean(st); m.maxSolveMs = 1e3 * max(st);
m.maxSolveWarmMs = 1e3 * max(st(min(6, numel(st)):end));     % without the first five updates (solver warm-up)
m.pathTime = sum(pmAll) * cfg.Tmpc;
end

function q = localPrctile(x, p)
x = sort(x(isfinite(x)));
if isempty(x), q = NaN; return; end
q = x(max(1, min(numel(x), ceil(p/100 * numel(x)))));
end
