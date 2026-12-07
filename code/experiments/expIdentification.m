function R = expIdentification(cfg)
%EXPIDENTIFICATION Offline design: FRD experiments, local models, scheduled
% servo bank, mu-margin map, certified envelope and servo-lag estimate.
fprintf('[1/8] Identification and margin design\n');
t0 = tic;
R.frdData = runFrdExperiments(cfg);
R.models = fitLocalModels(cfg, R.frdData);
R.bank = designServoBank(cfg, R.models);
R.map = computeMuMap(cfg, R.frdData, R.bank, R.models);
R.env = buildEnvelope(cfg, R.map);
R.tauS = identifyServoLag(cfg, R.bank);
R.val = validateEnvelope(cfg, R.bank, R.env);
R.designTime = toc(t0);
m = R.map; [KK, VV] = meshgrid(m.curvGrid, m.speedGrid);
T = table(VV(:), KK(:), m.M(:), m.Mrs(:), m.nominalTracking(:), m.nominalActuator(:), ...
    m.conf(:), m.safe(:), 'VariableNames', {'speed', 'curvature', 'margin_rp', 'margin_rs', ...
    'nominal_tracking_peak', 'nominal_actuator_peak', 'confidence', 'certified'});
writetable(T, fullfile(cfg.paths.tables, 'margin_map.csv'));
kk = (0:0.1:cfg.lim.kappaMax).';
writetable(table(kk, interp1(R.env.kq, R.env.vCap, kk), 'VariableNames', {'curvature', 'certified_speed'}), ...
    fullfile(cfg.paths.tables, 'certified_envelope.csv'));
g = R.bank;
S = table(VV(:), KK(:), reshape(R.models.K(1,:,:), [], 1), reshape(R.models.K(2,:,:), [], 1), ...
    reshape(R.models.tau1(1,:,:), [], 1), reshape(R.models.tau1(2,:,:), [], 1), ...
    reshape(g.Kp(1,:,:), [], 1), reshape(g.Ki(1,:,:), [], 1), reshape(g.Kp(2,:,:), [], 1), reshape(g.Ki(2,:,:), [], 1), ...
    'VariableNames', {'speed', 'curvature', 'K_v', 'K_r', 'tau_v', 'tau_r', 'Kp_v', 'Ki_v', 'Kp_r', 'Ki_r'});
writetable(S, fullfile(cfg.paths.tables, 'local_models_and_gains.csv'));
fprintf('      certified %d of %d grid points; vCap(0) = %.2f m/s; servo lag %.2f s; %.0f s\n', ...
    nnz(m.safe), numel(m.safe), R.env.vCap(1), R.tauS, R.designTime);
fprintf('      envelope check: max violation fraction inside certified set %.3f; %.0f%% of non-certified points violate\n', ...
    R.val.violInsideCertified, 100*R.val.fracOutsideViolating);
nQ = numel(m.freqMu);
fprintf('      uncertainty structure: part of a response row outside the row-scaling set, at most %.3f of the row\n', ...
    max(m.rowResidual(:)));
fprintf('      mu peak at the quasi-static point at %d of %d grid points, at the lowest tone at %d\n', ...
    nnz(m.peakIndex == nQ), numel(m.peakIndex), nnz(m.peakIndex == 1));
saveStruct(fullfile(cfg.paths.data, 'identification.mat'), R);
end
