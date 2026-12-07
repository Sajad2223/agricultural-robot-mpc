function make_figures(mode)
%MAKE_FIGURES Build every manuscript figure from saved results.
%   make_figures('paper') reads results/paper/data, writes PDF + PNG to
%   results/paper/figures and copies the PDFs to Overleaf/figures.
if nargin < 1, mode = 'paper'; end
addpath(genpath(fileparts(mfilename('fullpath'))));
cfg = covConfig(mode);
D = load(fullfile(cfg.paths.data, 'identification.mat'));
mix = load(fullfile(cfg.paths.data, 'benchmark_mixed.mat'));
soft = load(fullfile(cfg.paths.data, 'benchmark_soft.mat'));
par = load(fullfile(cfg.paths.data, 'benchmark_pareto.mat'));
farm = load(fullfile(cfg.paths.data, 'farm.mat'));
fam = load(fullfile(cfg.paths.data, 'family.mat'));
adg = load(fullfile(cfg.paths.data, 'adaptive_gradient.mat'));
S = style();

figIdentification(cfg, D, S);
figMarginMap(cfg, D, S);
figManeuver(cfg, D, soft, S);
figMonteCarlo(cfg, mix, soft, par, S);
figFarmMap(cfg, farm, S);
figFarmTime(cfg, farm, S);
figCoverage(cfg, farm, S);
figFamily(cfg, fam, S);
figSelection(cfg, D, fam, adg, S);
figTradeoff(cfg, S);

if strcmp(mode, 'paper')
    f = dir(fullfile(cfg.paths.figures, '*.pdf'));
    for i = 1:numel(f)
        copyfile(fullfile(f(i).folder, f(i).name), fullfile(cfg.paths.paperFigures, f(i).name));
    end
end
close all;
end

% ------------------------------------------------------------------ style
function S = style()
S.col1 = 3.45; S.col2 = 7.1;                       % IEEE column widths [in]
S.fs = 8; S.font = 'Times';
S.c.pp = [0.45 0.45 0.45]; S.c.mpc = [0.00 0.45 0.70]; S.c.mu = [0.84 0.37 0.00];
S.c.ref = [0 0 0]; S.c.r1 = [0.05 0.35 1.00]; S.c.r2 = [0.92 0.05 0.62];   % vivid blue / magenta on the field image
S.c.ad = [0.00 0.62 0.45]; S.c.fx = [0.80 0.47 0.65]; S.c.or = [0 0 0];       % proposed, formula family, oracle
S.ramp = [0.99 0.72 0.38; 0.93 0.52 0.16; 0.74 0.33 0.02; 0.42 0.16 0.00]; % envelope levels 0..3
S.lab = struct('pp', 'Pure pursuit', 'mpc', 'Nominal MPC', 'mpc_mu', 'Fixed envelope', ...
    'mpc_ad', 'Online levels (proposed)', 'mpc_or', 'Oracle', 'mpc_fxad', 'Formula family');
end

function fig = newFig(S, w, h)
fig = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 w h], 'Color', 'w', ...
    'DefaultAxesFontSize', S.fs, 'DefaultAxesFontName', S.font, 'DefaultTextFontName', S.font, ...
    'DefaultTextFontSize', S.fs, 'DefaultAxesLineWidth', 0.5, 'DefaultLineLineWidth', 1.0, ...
    'DefaultAxesTickDir', 'out', 'DefaultAxesBox', 'off');
end

function save2(cfg, fig, name)
exportgraphics(fig, fullfile(cfg.paths.figures, [name '.pdf']), 'ContentType', 'vector');
print(fig, fullfile(cfg.paths.figures, [name '.png']), '-dpng', '-r300');   % exportgraphics draws stray lines in some PNGs
end

function c = ctrlColor(S, name)
switch name
    case 'pp', c = S.c.pp; case 'mpc', c = S.c.mpc; case 'mpc_ad', c = S.c.ad;
    case {'mpc_fxad', 'mpc_fx'}, c = S.c.fx; case 'mpc_or', c = S.c.or; otherwise, c = S.c.mu;
end
end

% ------------------------------------------------- Fig: identification
function figIdentification(cfg, D, S)
f = D.frdData; w = f.freq; iv = 4; ik = 8;        % (0.48 m/s, 0.9 1/m)
fig = newFig(S, S.col1, 2.5);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
G = squeeze(abs(f.G(2, 2, :, :, iv, ik)));
hF = plot(ax, w, G(:, 2:end), 'Color', [0.75 0.75 0.75], 'LineWidth', 0.5);
hN = plot(ax, w, G(:, 1), 'Color', S.c.mpc, 'LineWidth', 1.3);
m = D.models; s = 1i*w(:);
gh = abs(m.K(2,iv,ik) ./ ((m.tau1(2,iv,ik)*s + 1) .* (m.tau2(2,iv,ik)*s + 1)));
hM = plot(ax, w, gh, '--', 'Color', S.c.mu, 'LineWidth', 1.0);
set(ax, 'XScale', 'log', 'YScale', 'log'); xlim(ax, [w(1) w(end)]); grid(ax, 'on');
ylabel(ax, '|G_{rr}(j\omega)|');
legend(ax, [hN, hF(1), hM], {'reference FRD', 'sampled vehicles', 'fitted model'}, ...
    'Location', 'southwest', 'Box', 'off');
title(ax, sprintf('(a) yaw-rate channel at v = %.2f m/s, \\kappa = %.1f m^{-1}', ...
    f.speedGrid(iv), f.curvGrid(ik)), 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on');
cr = D.map.coverRaw(:, :, iv, ik); cf = D.map.cover(:, :, iv, ik);
plot(ax, w, cr(:,1), 'o', 'Color', S.c.mpc, 'MarkerSize', 3);
plot(ax, w, cf(:,1), '-', 'Color', S.c.mpc);
plot(ax, w, cr(:,2), 's', 'Color', S.c.mu, 'MarkerSize', 3);
plot(ax, w, cf(:,2), '-', 'Color', S.c.mu);
set(ax, 'XScale', 'log'); xlim(ax, [w(1) w(end)]); ylim(ax, [0 1.5]); yticks(ax, 0:0.5:1.5); grid(ax, 'on');   % headroom for the legend
xlabel(ax, 'frequency \omega (rad/s)'); ylabel(ax, 'relative spread');
legend(ax, {'speed: data', 'speed: cover l_v', 'yaw: data', 'yaw: cover l_r'}, ...
    'Location', 'north', 'Box', 'off', 'NumColumns', 2, 'FontSize', 7);
title(ax, '(b) family spread and first-order covers', 'FontWeight', 'normal');
save2(cfg, fig, 'fig_identification');
end

% ---------------------------------------------------- Fig: margin map
function figMarginMap(cfg, D, S)
m = D.map; env = D.env; val = D.val;
fig = newFig(S, S.col1, 3.5);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
kf = linspace(m.curvGrid(1), m.curvGrid(end), 121); vf = linspace(m.speedGrid(1), m.speedGrid(end), 81);
[KK, VV] = meshgrid(kf, vf);
Mf = interpGrid(m.speedGrid, m.curvGrid, m.M, VV, KK);
imagesc(ax, kf, vf, Mf); set(ax, 'YDir', 'normal'); colormap(ax, parula);
clim(ax, [0.5 1.7]); cb = colorbar(ax); cb.Label.String = 'margin M';
[kg, vg] = meshgrid(m.curvGrid, m.speedGrid);
plot(ax, kg(:), vg(:), 'k.', 'MarkerSize', 4);
kb = [-fliplr(env.kq), env.kq]; vb = [fliplr(env.vCap), env.vCap];
plot(ax, kb, vb, 'w-', 'LineWidth', 2.0); plot(ax, kb, vb, 'k-', 'LineWidth', 0.9);
axis(ax, [kf(1) kf(end) vf(1) vf(end)]);
ylabel(ax, 'speed v (m/s)');
title(ax, '(a) margin and certified envelope', 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on');
imagesc(ax, val.kq, val.vq, 100*val.violationFraction); set(ax, 'YDir', 'normal');
colormap(ax, flipud(gray)); clim(ax, [0 100]); cb = colorbar(ax);
cb.Label.String = 'violating vehicles (%)';
plot(ax, env.kq, env.vCap, 'w-', 'LineWidth', 2.0);
plot(ax, env.kq, env.vCap, '-', 'Color', S.c.mu, 'LineWidth', 1.1);
axis(ax, [val.kq(1) val.kq(end) val.vq(1) val.vq(end)]);
xlabel(ax, 'curvature \kappa (m^{-1})'); ylabel(ax, 'speed v (m/s)');
title(ax, '(b) closed-loop test', 'FontWeight', 'normal');
save2(cfg, fig, 'fig_margin_map');
end

% ------------------------------------------------ Fig: single maneuver
function figManeuver(cfg, D, soft, S)
% median fast-robot soft-soil U-turn draw (by nominal-MPC peak error)
B = benchmarkPaths(cfg); b = 1;
iMax = strcmp(soft.fields, 'maxEy'); cM = find(strcmp(soft.names, 'mpc'));
fast = find(soft.cruise > mean(cfg.farm.cruise));
x = soft.M(fast, b, cM, iMax); [~, o] = sort(x); k = fast(o(ceil(numel(o)/2)));
d = drawBenchmark(cfg, B, k, 'soft');
names = {'mpc', 'mpc_mu'}; L = cell(1, 2);
for c = 1:2
    ctrl = makeController(cfg, names{c}, D.map, D.tauS);
    path = speedProfile(cfg, B(b).path, d.cruise, ctrl.env, true);
    legs = struct('path', path, 'dwell', 0, 'target', 0, 'isLoop', false);
    x0 = [path.x(1) - d.offset*sin(path.psi(1)); path.y(1) + d.offset*cos(path.psi(1)); path.psi(1) + d.headErr];
    out = simulateRoute(cfg, legs, ctrl, D.bank, d.P, d.terrain{b}, D.map, ...
        struct('seed', d.seed + b, 'maxTime', 240, 'x0', x0));
    L{c} = out.log;
end
p = B(b).path;
fig = newFig(S, S.col1, 4.6);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, p.x, p.y, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 2.2);
for c = 1:2, plot(ax, L{c}.x, L{c}.y, '-', 'Color', ctrlColor(S, names{c})); end
axis(ax, 'equal'); xlim(ax, [3 8.5]); ylabel(ax, 'y (m)'); xlabel(ax, 'x (m)');
legend(ax, {'reference', S.lab.mpc, S.lab.mpc_mu}, 'Location', 'west', 'Box', 'off');
title(ax, '(a) headland U-turn on soft soil, fast vehicle', 'FontWeight', 'normal');
lab = {'|e_y| (m)', 'speed v (m/s)', 'yaw actuator (rad/s)'};
for r = 1:3
    ax = nexttile(tl); hold(ax, 'on');
    for c = 1:2
        pm = L{c}.mode == 1 & isfinite(L{c}.ey);
        pm(find(pm, 2, 'last')) = false;        % drop the arrival samples
        s = L{c}.sPath(pm);
        switch r
            case 1, y = abs(L{c}.ey(pm));
            case 2, y = L{c}.v(pm);
            case 3, y = L{c}.uAct(pm, 2);
        end
        plot(ax, s, y, '-', 'Color', ctrlColor(S, names{c}));
        if r == 2, plot(ax, s, L{c}.vCmd(pm), ':', 'Color', ctrlColor(S, names{c})); end
    end
    if r == 3, yline(ax, cfg.plant.uMax(2), 'k--', 'LineWidth', 0.6); end
    xlim(ax, [3 p.s(end)]); ylabel(ax, lab{r}); grid(ax, 'on');
    xl = [6, 6 + pi]; yl = ylim(ax);
    patch(ax, xl([1 2 2 1]), yl([1 1 2 2]), [0 0 0], 'FaceAlpha', 0.05, 'EdgeColor', 'none');
    if r == 3, xlabel(ax, 'arc length s (m)'); end
end
save2(cfg, fig, 'fig_maneuver');
end

function pointLabel(ax, x, y, str, ha, va, col)
% text label next to a marker on a log-y axis, offset away from the marker
switch va, case 'top', y = 0.90*y; case 'bottom', y = 1.10*y; end
switch ha, case 'left', str = ['  ' str]; case 'right', str = [str '  ']; end
text(ax, x, y, str, 'FontSize', 6.5, 'Color', col, 'HorizontalAlignment', ha, 'VerticalAlignment', va);
end

% ------------------------------------------------- Fig: Monte Carlo
function figMonteCarlo(cfg, mix, soft, par, S)
fig = newFig(S, S.col2, 2.35);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
sets = {mix, soft}; ttl = {'(a) mixed soil', '(b) soft soil'};
for a = 1:2
    R = sets{a}; ax = nexttile(tl); hold(ax, 'on');
    iMax = strcmp(R.fields, 'maxEy'); fast = R.cruise > mean(cfg.farm.cruise);
    h = gobjects(1, numel(R.names));
    for c = 1:numel(R.names)
        x = sort(reshape(R.M(fast, :, c, iMax), [], 1));
        h(c) = stairs(ax, x, (1:numel(x)).'/numel(x), 'Color', ctrlColor(S, R.names{c}));
    end
    set(ax, 'XScale', 'log'); xlim(ax, [0.02 1]); ylim(ax, [0 1]); grid(ax, 'on');
    xlabel(ax, 'peak |e_y| per run (m)'); if a == 1, ylabel(ax, 'cumulative fraction of runs'); end
    title(ax, [ttl{a} ', fast vehicle'], 'FontWeight', 'normal');
    if a == 1
        lg = legend(ax, h, cellfun(@(n) S.lab.(n), R.names, 'UniformOutput', false), ...
            'Location', 'southeast', 'Box', 'off');
        lg.ItemTokenSize = [12 6];                   % short line samples keep the legend off the curves
    end
end
ax = nexttile(tl); hold(ax, 'on');
iMax = strcmp(par.fields, 'maxEy'); iT = strcmp(par.fields, 'time');
fast = par.cruise > mean(cfg.farm.cruise);
isT = startsWith(par.names, 'mpc_m'); val = cellfun(@(n) str2double(n(6:end))/100, par.names);
p95 = zeros(1, numel(par.names)); tm = p95;
for c = 1:numel(par.names)
    x = sort(reshape(par.M(fast, :, c, iMax), [], 1));
    p95(c) = x(ceil(0.95*numel(x)));
    tm(c) = mean(sum(par.M(fast, :, c, iT), 2));
end
h1 = plot(ax, tm(isT), p95(isT), 'o-', 'Color', S.c.mu, 'MarkerFaceColor', S.c.mu, 'MarkerSize', 3.5);
h2 = plot(ax, tm(~isT), p95(~isT), 's--', 'Color', S.c.mpc, 'MarkerFaceColor', 'w', 'MarkerSize', 3.5);
% point labels, placed by hand so that the two families do not overlap
haT = {'left', 'right', 'right', 'center', 'center', 'center'};
vaT = {'middle', 'middle', 'top', 'top', 'top', 'top'};
haS = {'right', 'left', 'left', 'center', 'center', 'center'};
vaS = {'middle', 'middle', 'bottom', 'bottom', 'bottom', 'bottom'};
jT = find(isT); jS = find(~isT);
for n = 1:numel(jT), pointLabel(ax, tm(jT(n)), p95(jT(n)), sprintf('%.2f', val(jT(n))), haT{min(n, 6)}, vaT{min(n, 6)}, S.c.mu); end
for n = 1:numel(jS), pointLabel(ax, tm(jS(n)), p95(jS(n)), sprintf('%.1f', val(jS(n))), haS{min(n, 6)}, vaS{min(n, 6)}, S.c.mpc); end
set(ax, 'YScale', 'log'); ylim(ax, [0.028 0.7]); yticks(ax, [0.03 0.05 0.1 0.2 0.5]);
grid(ax, 'on'); xlabel(ax, 'time for four maneuvers (s)'); ylabel(ax, '95th percentile of peak |e_y| (m)');
legend(ax, [h1 h2], {'margin threshold', 'uniform scaling'}, 'Location', 'northeast', 'Box', 'off');
title(ax, '(c) conservatism, soft soil', 'FontWeight', 'normal');
save2(cfg, fig, 'fig_monte_carlo');
end

% ----------------------------------------------------- Fig: farm map
function figFarmMap(cfg, farm, S)
field = loadField(cfg); px = field.m2px;
c = find(strcmp(farm.names, 'mpc_ad'));                 % proposed controller when it was run
if isempty(c), c = find(strcmp(farm.names, 'mpc_mu')); end
r = farm.res{1, c};
img = permute(field.image, [2 1 3]);                     % rotate: long side horizontal
fig = newFig(S, S.col2, 3.25);
ax = axes(fig); hold(ax, 'on');
image(ax, [0 size(img, 2)]/px, [0 size(img, 1)]/px, img);
set(ax, 'YDir', 'reverse'); axis(ax, 'image');
cols = {S.c.r1, S.c.r2}; h = gobjects(1, 3);
for q = 1:2
    L = r.robot(q).log;
    plot(ax, L.y, L.x, '-', 'Color', 'w', 'LineWidth', 2.4);              % white halo
    h(q) = plot(ax, L.y, L.x, '-', 'Color', cols{q}, 'LineWidth', 1.3);
    plot(ax, L.y(1), L.x(1), 'o', 'MarkerFaceColor', cols{q}, 'MarkerEdgeColor', 'w', 'MarkerSize', 5);
    plot(ax, L.y(end), L.x(end), 's', 'MarkerFaceColor', cols{q}, 'MarkerEdgeColor', 'w', 'MarkerSize', 5);
    R = field.rectangles(farm.plan.robot(q).targetRects, :) / px;
    for i = 1:size(R, 1)
        h(3) = rectangle(ax, 'Position', [R(i,2), R(i,1), R(i,4), R(i,3)], 'EdgeColor', [1 0.9 0], 'LineWidth', 1.0);
        text(ax, R(i,2) + R(i,4)/2, R(i,1) + R(i,3)/2, sprintf('%d', i), 'Color', 'w', 'FontSize', 6.5, ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    end
end
% direction of travel (an arrowhead every 40 m, on straight parts only) and
% labels at the start and end positions; drawn last so that they stay on top
lab = {'start', 'end'};
labOff = {[0 -4; 0 -4], [0 -4; 0 14.5]};         % label offsets [along y, along x] in m: {vehicle}(start/end, :)
for q = 1:2
    L = r.robot(q).log; P = [L.y(:), L.x(:)];           % plot coordinates: horizontal, vertical
    sd = [0; cumsum(hypot(diff(P(:,1)), diff(P(:,2))))];
    [su, iu] = unique(sd); at = @(s) interp1(su, P(iu, :), s);
    for s0 = 20:40:sd(end) - 20
        ok = false;
        for ds = 0:12                                   % move ahead until the path is straight over 4 m
            a = at(s0 + ds - 2); b = at(s0 + ds + 2);
            if norm(b - a) > 3.9, ok = true; break; end
        end
        if ~ok, continue; end
        t = (b - a) / norm(b - a); n = [-t(2) t(1)]; m = (a + b) / 2;
        V = [m + 2.4*t; m - 1.6*t + 1.6*n; m - 1.6*t - 1.6*n];
        patch(ax, V(:,1), V(:,2), cols{q}, 'EdgeColor', 'w', 'LineWidth', 0.4);
    end
    idx = [1 size(P, 1)];
    for e = 1:2
        c0 = P(idx(e), :) + labOff{q}(e, :);
        ha = 'center'; if c0(1) < 12, ha = 'left'; elseif c0(1) > size(img, 2)/px - 12, ha = 'right'; end
        text(ax, c0(1), c0(2), lab{e}, 'Color', cols{q}, 'FontSize', 7, 'FontWeight', 'bold', ...
            'HorizontalAlignment', ha, 'VerticalAlignment', 'bottom', 'BackgroundColor', 'w', 'Margin', 2);   % the exported text is wider than its on-screen extent
    end
end
xlabel(ax, 'y (m)'); ylabel(ax, 'x (m)');
hy = plot(ax, nan, nan, '-', 'Color', [1 0.9 0], 'LineWidth', 1.0);
legend(ax, [h(1) h(2) hy], {'Vehicle 1 (slow)', 'Vehicle 2 (fast)', 'target plant rows'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal', 'Box', 'off', 'AutoUpdate', 'off');
save2(cfg, fig, 'fig_farm_map');
end

% -------------------------------------------------- Fig: farm time histories
function figFarmTime(cfg, farm, S)
k = find(farm.soil == "soft", 1); q = 2;
names = {'mpc', 'mpc_mu'};
fig = newFig(S, S.col1, 4.4);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(1, 4); for r = 1:4, ax(r) = nexttile(tl); hold(ax(r), 'on'); grid(ax(r), 'on'); end
% window: the first transit leg with fillets, shown against arc length
for c = 1:2
    res = farm.res{k, strcmp(farm.names, names{c})};
    L = res.robot(q).log; legs = res.robot(q).legs;
    nArc = arrayfun(@(g) nnz(diff([0; abs(g.path.kappa) > 0.1]) == 1), legs);
    lg = find(nArc >= 2 & ~[legs.isLoop], 1);
    in = L.leg == lg & L.mode == 1 & isfinite(L.ey);
    in(find(in, 2, 'last')) = false;            % drop the arrival samples
    s = L.sPath(in);
    col = ctrlColor(S, names{c});
    plot(ax(1), s, abs(L.ey(in)), '-', 'Color', col);
    plot(ax(2), s, L.v(in), '-', 'Color', col); plot(ax(2), s, L.vCmd(in), ':', 'Color', col);
    plot(ax(3), s, L.uAct(in, 2), '-', 'Color', col);
    plot(ax(4), s, L.margin(in), '-', 'Color', col);
    if c == 1
        p = legs(lg).path; arc = abs(p.kappa) > 0.1; d = diff([0; arc; 0]);
        a0 = p.s(d(1:end-1) == 1); a1 = p.s(find(d == -1) - 1);
    end
end
yline(ax(3), cfg.plant.uMax(2), 'k--', 'LineWidth', 0.6); yline(ax(3), -cfg.plant.uMax(2), 'k--', 'LineWidth', 0.6);
yline(ax(4), cfg.mu.threshold, 'k--', 'LineWidth', 0.6);
lab = {'|e_y| (m)', 'speed v (m/s)', 'yaw actuator (rad/s)', 'margin M'};
ylim(ax(1), [0 0.4]);                               % headroom for the legend
for r = 1:4
    ylabel(ax(r), lab{r}); yl = ylim(ax(r));
    for i = 1:numel(a0)
        patch(ax(r), [a0(i) a1(i) a1(i) a0(i)], yl([1 1 2 2]), [0 0 0], 'FaceAlpha', 0.06, 'EdgeColor', 'none');
    end
    ylim(ax(r), yl);
end
xlabel(ax(4), 'arc length along the transit leg (m)');
legend(ax(1), {S.lab.mpc, S.lab.mpc_mu}, 'Location', 'north', 'Orientation', 'horizontal', 'Box', 'off');
title(ax(1), 'Vehicle 2, soft soil, transit leg with corner fillets', 'FontWeight', 'normal');
linkaxes(ax, 'x'); xlim(ax(1), [0 p.s(end)]);       % the leg ends with a stop
save2(cfg, fig, 'fig_farm_time');
end

% ----------------------------------------------------- Fig: coverage cost
function figCoverage(cfg, farm, S)
fig = newFig(S, S.col1, 2.1);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
show = intersect({'pp', 'mpc', 'mpc_mu', 'mpc_ad'}, farm.names, 'stable');
h = gobjects(1, numel(show) + 1);
for c = 1:numel(show)
    cv = farm.res{1, strcmp(farm.names, show{c})}.coverage;
    h(c) = stairs(ax, cv.t/60, cv.H, '-', 'Color', ctrlColor(S, show{c}));
end
cv = farm.resNear.coverage;
h(end) = stairs(ax, cv.t/60, cv.H, ':', 'Color', S.c.mu, 'LineWidth', 1.2);
xlabel(ax, 'time (min)'); ylabel(ax, 'remaining target area H (m^2)');
legend(ax, h, [cellfun(@(n) S.lab.(n), show, 'UniformOutput', false), {'Fixed envelope, nearest vehicle allocation'}], ...
    'Location', 'southoutside', 'NumColumns', 2, 'Box', 'off');
save2(cfg, fig, 'fig_coverage');
end

% ----------------------------------------------------- Fig: envelope family
function figFamily(cfg, fam, S)
e = fam.env; fx = staticAuthorityEnvelope(cfg); st = staticEnvelope(cfg, 1);
nL = size(fam.full, 1);
fig = newFig(S, S.col1, 2.5);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
h = gobjects(1, nL + 3);
h(nL + 2) = plot(ax, st.kq, st.vCap, ':', 'Color', [0.45 0.45 0.45]);
h(nL + 3) = plot(ax, fx.kq, fx.vCap, '--', 'Color', S.c.fx);
h(nL + 1) = plot(ax, e.kq, fam.tr(nL, :), '-.', 'Color', S.ramp(nL, :), 'LineWidth', 0.8);
for l = 1:nL
    h(l) = plot(ax, e.kq, fam.full(l, :), '-', 'Color', S.ramp(l, :), 'LineWidth', 1.4);
end
xlabel(ax, 'curvature |\kappa| (m^{-1})'); ylabel(ax, 'speed cap (m/s)');
xlim(ax, [0 cfg.lim.kappaMax]); ylim(ax, [0.05 0.75]);
lab = arrayfun(@(l) sprintf('level %d', l), 0:nL-1, 'UniformOutput', false);
lab{1} = 'level 0 (whole family)'; lab{nL} = sprintf('level %d (firmest)', nL - 1);
legend(ax, h, [lab, {sprintf('level %d, traction only', nL - 1), 'static limits', 'static formula, worst case'}], ...
    'Location', 'southwest', 'Box', 'off', 'FontSize', 7);
save2(cfg, fig, 'fig_family');
end

% --------------------------------------------- Fig: online level selection
function figSelection(cfg, D, fam, adg, S)
% U-turn on gradient soil, fast vehicle: the draw with the median time gain
% of the online selection over the fixed envelope
M = D.map; M.fam = fam.env; e = fam.env; nL = size(e.etaMin, 2);
B = benchmarkPaths(cfg); b = 1;
iT = strcmp(adg.fields, 'time'); fast = find(adg.cruise > mean(cfg.farm.cruise));
gain = adg.M(fast, b, strcmp(adg.names, 'mpc_mu'), iT) - adg.M(fast, b, strcmp(adg.names, 'mpc_ad'), iT);
[~, o] = sort(gain); k = fast(o(ceil(numel(o)/2)));
d = drawBenchmark(cfg, B, k, 'gradient');
names = {'mpc_mu', 'mpc_or', 'mpc_ad'}; L = cell(1, 3);
for c = 1:3
    ctrl = makeController(cfg, names{c}, M, D.tauS);
    path = speedProfile(cfg, B(b).path, d.cruise, ctrl.envProfile, true);
    legs = struct('path', path, 'dwell', 0, 'target', 0, 'isLoop', false);
    x0 = [path.x(1) - d.offset*sin(path.psi(1)); path.y(1) + d.offset*cos(path.psi(1)); path.psi(1) + d.headErr];
    out = simulateRoute(cfg, legs, ctrl, D.bank, d.P, d.terrain{b}, M, ...
        struct('seed', d.seed + b, 'maxTime', 240, 'x0', x0, 'kick', d.kick));
    L{c} = out.log;
end
p = B(b).path; arc = [6, 6 + pi];
fig = newFig(S, S.col1, 3.8);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(1, 4); for r = 1:4, ax(r) = nexttile(tl); hold(ax(r), 'on'); grid(ax(r), 'on'); end
sty = {'-', '--', '-'}; h = gobjects(1, 3);
for c = 1:3
    pm = L{c}.mode == 1 & isfinite(L{c}.ey); pm(find(pm, 2, 'last')) = false;
    h(c) = plot(ax(1), L{c}.sPath(pm), L{c}.vCmd(pm), sty{c}, 'Color', ctrlColor(S, names{c}));
end
ylabel(ax(1), 'v^c (m/s)'); ylim(ax(1), [0.1 0.75]);
legend(ax(1), h, {'fixed envelope', 'oracle', 'online levels'}, 'Location', 'northoutside', ...
    'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 7, 'AutoUpdate', 'off');
A = L{3}; pm = A.mode == 1 & isfinite(A.ey); pm(find(pm, 2, 'last')) = false; s = A.sPath(pm);
eta = A.g(pm, :) .* [d.P.aV, d.P.aR] ./ cfg.plant.gNom.';
lab = {'\eta_v', '\eta_r'};
for c = 1:2
    a = ax(1 + c);
    lcb = A.lcb(pm, c); lcb(~A.estValid(pm, c)) = NaN;
    for l = 2:nL, yline(a, e.etaMin(c, l), ':', 'Color', S.ramp(l, :), 'LineWidth', 0.8); end
    hT = plot(a, s, eta(:, c), '-', 'Color', [0.55 0.55 0.55]);
    hL = plot(a, s, lcb, '-', 'Color', S.c.ad);
    ylabel(a, lab{c});
    if c == 1
        lgE = legend(a, [hT hL], {'true', 'lower bound'}, 'Location', 'southeast', 'Orientation', 'horizontal', ...
            'Box', 'off', 'FontSize', 7, 'AutoUpdate', 'off');
    end
end
lvT = mod(A.levelTrue(pm), nL); lrT = floor(A.levelTrue(pm) / nL);
lv = mod(A.level(pm), nL); lr = floor(A.level(pm) / nL);
tint = @(c) 1 - 0.38 * (1 - c);                     % light version of a colour for the true levels
plot(ax(4), s, lvT, '-', 'Color', tint(S.c.ad), 'LineWidth', 2.4);
plot(ax(4), s, lrT, '-', 'Color', tint(S.c.mu), 'LineWidth', 2.4);
h1 = plot(ax(4), s, lv, '-', 'Color', S.c.ad); h2 = plot(ax(4), s, lr, '-', 'Color', S.c.mu);
ylim(ax(4), [-0.3 nL - 0.5]); yticks(ax(4), 0:nL-1); ylabel(ax(4), 'level');
% labels above the axes, in the gap between the panels, clear of the level lines
labArgs = {'Units', 'normalized', 'VerticalAlignment', 'bottom', 'FontSize', 7};
text(ax(4), 0.02, 1.04, 'traction', 'Color', get(h1, 'Color'), labArgs{:});
text(ax(4), 0.22, 1.04, 'turning', 'Color', get(h2, 'Color'), labArgs{:});
text(ax(4), 0.40, 1.04, 'wide light lines: true levels', 'Color', [0.35 0.35 0.35], labArgs{:});
xlabel(ax(4), 'arc length s (m)');
for r = 1:4
    yl = ylim(ax(r));
    patch(ax(r), arc([1 2 2 1]), yl([1 1 2 2]), [0 0 0], 'FaceAlpha', 0.05, 'EdgeColor', 'none');
    ylim(ax(r), yl); xlim(ax(r), [0 p.s(end)]);
end
% the legend of the eta_v panel goes into the lower right corner, clear of
% the curves and of the threshold lines
drawnow; lgE.Units = 'normalized'; ap = ax(2).InnerPosition; lp = lgE.Position;
lgE.Position = [ap(1) + ap(3) - lp(3) - 0.01, ap(2) + 0.004, lp(3), lp(4)];
save2(cfg, fig, 'fig_selection');
end

% ------------------------------------------------- Fig: cost of the certificate
function figTradeoff(cfg, S)
T = readtable(fullfile(cfg.paths.tables, 'tradeoff.csv'), 'TextType', 'char');
isC = strcmp(T.family, 'certified'); isF = strcmp(T.family, 'formula');
dC = strcmp(T.controller, 'mpc_ad'); dF = strcmp(T.controller, 'mpc_fxad'); fx = strcmp(T.controller, 'mpc_mu');
fig = newFig(S, S.col1, 3.1);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ys = {max(100 * T.sat_soft, 1e-3), 100 * T.worst_outside};     % log axis: saturation floored at 0.001 %
lab = {'saturation, soft soil (%)', 'worst peak |e_y|, outside family (cm)'};
ttl = {'(a) actuator saturation on soft soil', '(b) worst path error outside the identified family'};
for r = 1:2
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); y = ys{r};
    h1 = plot(ax, T.time_gradient(isC), y(isC), 'o-', 'Color', S.c.ad, 'MarkerFaceColor', 'w', 'MarkerSize', 3.5);
    h2 = plot(ax, T.time_gradient(isF), y(isF), 's--', 'Color', S.c.fx, 'MarkerFaceColor', 'w', 'MarkerSize', 3.5);
    h3 = plot(ax, T.time_gradient(dC), y(dC), 'o', 'Color', S.c.ad, 'MarkerFaceColor', S.c.ad, 'MarkerSize', 5);
    plot(ax, T.time_gradient(dF), y(dF), 's', 'Color', S.c.fx, 'MarkerFaceColor', S.c.fx, 'MarkerSize', 5);
    h4 = plot(ax, T.time_gradient(fx), y(fx), 'd', 'Color', S.c.mu, 'MarkerFaceColor', S.c.mu, 'MarkerSize', 4.5);
    for i = find((isC | isF) & r == 1).'              % knob values, upper panel only
        if isC(i)                                   % certified: above right; formula: below left
            text(ax, T.time_gradient(i), y(i), sprintf('  %.2f', T.knob(i)), 'FontSize', 6, 'Color', S.c.ad, ...
                'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
        else
            text(ax, T.time_gradient(i), y(i), sprintf('%.2f  ', T.knob(i)), 'FontSize', 6, 'Color', S.c.fx, ...
                'VerticalAlignment', 'top', 'HorizontalAlignment', 'right');
        end
    end
    ylabel(ax, lab{r}); title(ax, ttl{r}, 'FontWeight', 'normal');
    if r == 1
        set(ax, 'YScale', 'log'); ylim(ax, [1e-3 100]); yticks(ax, 10.^(-3:2));
        legend(ax, [h1 h2 h3 h4], {'certified family (threshold)', 'formula family (scale)', 'design point', 'fixed envelope'}, ...
            'Location', 'northeast', 'Box', 'off', 'FontSize', 7);
    else
        xlabel(ax, 'mean maneuver time on gradient soil (s)');
    end
end
save2(cfg, fig, 'fig_tradeoff');
end
