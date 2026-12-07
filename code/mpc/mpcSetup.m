function mp = mpcSetup(cfg, tauS)
%MPCSETUP Constant data for the path-following MPC: difference operators,
% the servo-lag discretisation and LQR terminal weights on a speed grid.
%   tauS  effective servo lag [s] from identifyServoLag
N = cfg.mpc.N; T = cfg.Tmpc;
D = eye(N) - diag(ones(N-1, 1), -1);
mp.N = N; mp.D = D; mp.DtD = D.' * D; mp.tauS = tauS;
mp.a = exp(-T / tauS);                 % kappa_a+ = a kappa_a + (1-a) kappa_cmd
mp.b = (tauS / T) * (1 - mp.a);        % weight of kappa_a in the step average
mp.vGrid = cfg.lim.vMin:0.05:cfg.lim.vMax + 1e-9;
mp.P = zeros(3, 3, numel(mp.vGrid)); mp.Klqr = zeros(1, 3, numel(mp.vGrid));
Q = diag([cfg.mpc.qy, cfg.mpc.qpsi, 0]);
for i = 1:numel(mp.vGrid)
    [A, B] = mpcModel(mp, mp.vGrid(i), T);
    [P, K] = idare(A, B, Q, cfg.mpc.rk);
    mp.P(:,:,i) = P; mp.Klqr(:,:,i) = K;
end
mp.Q = Q;
% quadprog options (dense active-set, warm started)
mp.qpOpts = optimoptions('quadprog', 'Algorithm', 'active-set', 'Display', 'off', ...
    'MaxIterations', 200, 'OptimalityTolerance', 1e-7, 'ConstraintTolerance', 1e-8);
mp.useMpcSolver = exist('mpcActiveSetSolver', 'file') == 2;
if mp.useMpcSolver
    mp.asOpts = mpcActiveSetOptions('double');
    mp.asOpts.MaxIterations = 300;
end
end
