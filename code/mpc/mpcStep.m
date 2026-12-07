function [cmd, mem, info] = mpcStep(cfg, mp, path, loc, mem, env, envProj)
%MPCSTEP One receding-horizon update of the path-following MPC.
%
% Decision variables: speed and curvature commands over the horizon plus
% one envelope slack and one corridor slack.  The path-error model is the
% kinematic model in path coordinates, scheduled on the previous (shifted)
% speed plan vbar, with the servo layer represented by a first-order lag
% on the realized curvature kappa_a (see mpcModel):
%   e_y+     = e_y + T vbar e_psi
%   e_psi+   = e_psi + T vbar [ b kappa_a + (1-b) kappa - kappa_ref ]
%   kappa_a+ = a kappa_a + (1-a) kappa
% Hard constraints: static speed/curvature bounds and per-update rates.
% Soft constraints: the envelope cap v_k <= vCap(|kbar_k|) (margin penalty)
% and the tracking corridor |e_y| <= eyMax.  The first move is projected
% onto the envelope before it is issued.
%   loc: idx (nearest path sample), ey, epsi, kappaA (realized curvature)
%   mem: vPrev, kPrev, V, K (previous plan; empty on the first call)
%   envProj: envelope for the final projection (default: env)
tStart = tic;
if nargin < 7, envProj = env; end
N = mp.N; T = cfg.Tmpc; m = cfg.mpc; lim = cfg.lim;
nP = numel(path.s);

if isempty(mem.V)
    mem.V = max(mem.vPrev, lim.vMin) * ones(N, 1);
    mem.K = path.kappa(min(nP, loc.idx + round((0:N-1).' * T * mem.V(1) / path.ds)));
end
Vb = mem.V; Kb = mem.K;

% horizon references at the predicted arc lengths
sBar = path.s(loc.idx) + T * [0; cumsum(Vb(1:N-1))];
ik = min(nP, 1 + round((sBar - path.s(1)) / path.ds));
kRef = path.kappa(ik); vDes = path.vDes(ik);
lvl = []; lvl0 = [];
if isfield(path, 'level'), lvl = path.level(ik); lvl0 = path.level(loc.idx); end
cap = envCap(env, Kb, lvl);

% condensed prediction X = G*U + c,  U = [v_0..v_N-1, k_0..k_N-1]
nx = 3;
G = zeros(nx*N, 2*N); c = zeros(nx*N, 1);
Gk = zeros(nx, 2*N); ck = [loc.ey; loc.epsi; loc.kappaA];
for k = 1:N
    [A, B, E] = mpcModel(mp, Vb(k), T);
    Gk = A * Gk;
    Gk(:, N + k) = Gk(:, N + k) + B;
    ck = A * ck + E * kRef(k);
    G(nx*(k-1)+1:nx*k, :) = Gk; c(nx*(k-1)+1:nx*k) = ck;
end
[~, iv] = min(abs(mp.vGrid - Vb(N)));
Qbar = kron(eye(N), mp.Q); Qbar(end-nx+1:end, end-nx+1:end) = mp.P(:,:,iv);

nz = 2*N + 2;
H = zeros(nz); f = zeros(nz, 1);
H(1:2*N, 1:2*N) = G.' * Qbar * G + blkdiag(m.qv*eye(N) + m.rdv*mp.DtD, ...
    m.rk*eye(N) + m.rdk*mp.DtD);
H(2*N+1, 2*N+1) = m.rhoM; H(2*N+2, 2*N+2) = m.rhoC;
e1 = zeros(N, 1); e1(1) = 1;
f(1:2*N) = G.' * Qbar * c - [m.qv*vDes + m.rdv*e1*mem.vPrev; m.rk*kRef + m.rdk*e1*mem.kPrev];
H = (H + H.') / 2;

% inequality constraints A z <= b
Z = zeros(N); zc = zeros(N, 1);
Arate = [ mp.D, Z, zc, zc; -mp.D, Z, zc, zc; Z, mp.D, zc, zc; Z, -mp.D, zc, zc];
brate = [ lim.dvMax + e1*mem.vPrev; lim.dvMax - e1*mem.vPrev; ...
          lim.dkMax + e1*mem.kPrev; lim.dkMax - e1*mem.kPrev];
Aenv = [eye(N), Z, -ones(N, 1), zc]; benv = cap;
Gy = G(1:nx:end, :); cy = c(1:nx:end);
Acor = [ Gy, zc, -ones(N, 1); -Gy, zc, -ones(N, 1)];
bcor = [ m.eyMax - cy; m.eyMax + cy];
Aq = [Arate; Aenv; Acor]; bq = [brate; benv; bcor];
lb = [lim.vMin*ones(N, 1); -lim.kappaMax*ones(N, 1); 0; 0];
ub = [lim.vMax*ones(N, 1);  lim.kappaMax*ones(N, 1); inf; inf];

% feasible warm start: hold the previous command, slacks sized to fit
z0 = [min(max(mem.vPrev, lim.vMin), lim.vMax) * ones(N, 1); ...
      min(max(mem.kPrev, -lim.kappaMax), lim.kappaMax) * ones(N, 1); 0; 0];
z0(2*N+1) = max(0, max(z0(1:N) - cap));
z0(2*N+2) = max(0, max(Acor(:, 1:2*N) * z0(1:2*N) - bcor));
[z, ~, exitflag] = quadprog(H, f, Aq, bq, [], [], lb, ub, z0, mp.qpOpts);
ok = exitflag > 0 && ~isempty(z);
if ~ok, z = z0; end

v0 = z(1); k0 = z(N + 1);
[vC, kC, projected] = projectCommand(cfg, envProj, v0, k0, lvl0);
cmd = struct('v', vC, 'kappa', kC);
mem.vPrev = vC; mem.kPrev = kC;
mem.V = [z(2:N); z(N)]; mem.K = [z(N+2:2*N); z(2*N)];
info = struct('solveTime', toc(tStart), 'ok', ok, 'projected', projected, ...
    'slackM', z(2*N+1), 'slackC', z(2*N+2));
end
