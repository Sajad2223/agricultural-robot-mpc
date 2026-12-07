function [fam, Tenv] = familyDesign(cfg, D)
%FAMILYDESIGN Build, validate and tabulate the envelope family.
%   D  level-0 design from expIdentification.
% Saves family.mat and writes family_envelopes.csv (speed caps at five
% curvatures, validation outcome per level, and the static-formula curve).
fprintf('      envelope family\n');
t0 = tic;
fam = buildEnvelopeFamily(cfg, D);
fx = staticAuthorityEnvelope(cfg);
kk = [0 0.3 0.6 0.9 1.2]; nL = numel(fam.levels); rows = cell(0, 10);
kinds = {'full', 'tr'}; label = {'level %d', 'traction-only level %d'};
fprintf('      %-24s eta_v  eta_r | vCap at kappa = %s| inside viol., outside violating\n', 'envelope', sprintf('%.1f ', kk));
for q = 1:2
    for l = 1:nL
        if q == 2 && l == 1, continue; end           % traction-only level 0 is level 0
        vc = interp1(fam.env.kq, fam.(kinds{q})(l, :), kk);
        v = fam.val.(kinds{q}){l};
        eta = [cfg.fam.etaMin(1, l), cfg.fam.etaMin(2, 1 + (q == 1) * (l - 1))];
        name = sprintf(label{q}, l - 1);
        fprintf('      %-24s %.3f  %.3f | %s| %.3f, %.0f%%\n', name, eta, sprintf('%.3f ', vc), ...
            v.violInsideCertified, 100 * v.fracOutsideViolating);
        rows(end+1, :) = [{name}, num2cell([eta, vc, v.violInsideCertified, v.fracOutsideViolating])]; %#ok<AGROW>
    end
end
vf = interp1(fx.kq, fx.vCap, kk);
fprintf('      %-24s %.3f  %.3f | %s|\n', 'static formula', cfg.fam.etaMin(:, 1), sprintf('%.3f ', vf));
rows(end+1, :) = [{'static formula, worst case'}, num2cell([cfg.fam.etaMin(:, 1).', vf, NaN, NaN])];
Tenv = cell2table(rows, 'VariableNames', {'envelope', 'eta_v_min', 'eta_r_min', ...
    'v_k00', 'v_k03', 'v_k06', 'v_k09', 'v_k12', 'viol_inside', 'frac_outside_violating'});
writetable(Tenv, fullfile(cfg.paths.tables, 'family_envelopes.csv'));
saveStruct(fullfile(cfg.paths.data, 'family.mat'), fam);
fprintf('      family built and validated in %.0f s\n', toc(t0));
end
