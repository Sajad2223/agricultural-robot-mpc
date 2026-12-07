function cfg = covConfig(mode)
%COVCONFIG Central configuration for the margin-aware coverage study.
%   cfg = covConfig('paper')  full-size experiments used in the manuscript
%   cfg = covConfig('fast')   reduced sizes for smoke tests (same code path)
%
% Every number that appears in the manuscript parameter table is defined
% here and nowhere else.

if nargin < 1 || isempty(mode), mode = 'paper'; end
mode = char(lower(string(mode)));
assert(ismember(mode, {'paper','fast'}), 'mode must be ''paper'' or ''fast''.');

codeRoot = fileparts(mfilename('fullpath'));
root = fileparts(codeRoot);

cfg.mode = mode;
cfg.seed = 42;
cfg.paths.root = root;
cfg.paths.code = codeRoot;
cfg.paths.farm = fullfile(root, 'data', 'farm');
cfg.paths.results = fullfile(root, 'results', mode);
cfg.paths.tables = fullfile(cfg.paths.results, 'tables');
cfg.paths.figures = fullfile(cfg.paths.results, 'figures');
cfg.paths.data = fullfile(cfg.paths.results, 'data');
cfg.paths.paperFigures = fullfile(root, 'Overleaf', 'figures');

% ---------------------------------------------------------------- sampling
cfg.Tmpc = 0.20;            % outer (MPC) sample time [s]
cfg.Ts = 0.02;              % servo sample time [s]
cfg.nSub = round(cfg.Tmpc / cfg.Ts);

% ------------------------------------------------- validation ("truth") plant
% x = [x y psi v r ua_v ua_r]; Eqs. (plant) in the manuscript.
p.tauV = 0.45;  p.tauR = 0.32;      % drivetrain time constants [s]
p.tauAv = 0.12; p.tauAr = 0.10;     % actuator time constants [s]
p.Kv = 0.95;    p.Kr = 0.90;        % static gains [-]
p.cvr = 0.60;                       % turning-induced speed loss [1/rad]
p.crv = 0.80;                       % speed-induced yaw damping [1/m]
p.gNom = [0.90; 0.80];              % nominal terrain factors [traction; turning]
p.uMin = [0.0; -1.10];              % actuator command lower bounds [m/s, rad/s]
p.uMax = [0.90; 1.10];              % actuator command upper bounds
p.uRate = [1.5; 2.0];               % actuator rate limits [m/s^2, rad/s^2]
cfg.plant = p;

% Parametric uncertainty set Theta (identification campaign AND validation).
u.gV = [0.80 1.00];                 % longitudinal traction factor range
u.gR = [0.60 1.00];                 % turning-effectiveness factor range
u.actGain = [0.92 1.05];            % per-channel actuator gain mismatch
u.tauScale = [0.80 1.30];           % time-constant multipliers
u.couplingScale = [0.50 1.50];      % multipliers on cvr, crv
u.slipCoeff = [0.00 0.10];          % sideslip coefficient sigma_s [s]: vy = -sigma_s*v*r
u.yawBias = 0.010;                  % |yaw-rate bias| bound [rad/s]
u.noiseStd = [0.005; 0.005];        % speed / yaw-rate sensor noise std
u.poseNoiseStd = [0.02; 0.02; deg2rad(0.4)]; % position [m] and heading [rad]
cfg.unc = u;

% ----------------------------------------------------- static command limits
c.vMin = 0.15;  c.vMax = 0.70;      % path-mode speed range [m/s]
c.kappaMax = 1.20;                  % curvature limit [1/m]
c.rMax = 0.70;                      % yaw-rate limit [rad/s]
c.dvMax = 0.10;                     % speed increment per MPC update [m/s]
c.dkMax = 0.35;                     % curvature increment per MPC update [1/m]
cfg.lim = c;

% ------------------------------------------- identification grid and margin
cfg.id.speedGrid = [0.15 0.26 0.37 0.48 0.59 0.70];
cfg.id.curvGrid = [-1.2 -0.9 -0.6 -0.3 0 0.3 0.6 0.9 1.2];
cfg.id.freq = logspace(log10(0.3), log10(12), 15);    % [rad/s]
cfg.id.nSamples = 16;               % plants drawn from Theta per grid point
cfg.id.excAmp = [0.012; 0.016];     % base tone amplitude [m/s, rad/s]
cfg.id.preEmphasis = [0.30 3.5];    % tone gain min(max, |1 + j*w*tau|): [tau, max]
cfg.id.nPeriods = 24;               % measured periods (after 2 discarded)
cfg.id.confMin = 0.65;              % confidence threshold chi_bar

cfg.servo.tauC = [0.25; 0.25];      % SIMC closed-loop time constants [s]
cfg.servo.intMax = [0.6; 0.6];      % integrator clamp (in actuator units)
cfg.servo.tauAw = 0.30;             % anti-windup back-calculation time [s]
cfg.servo.tauRef = 0.10;            % reference prefilter time constant [s]

w.Ms = 3.0;                         % high-frequency relative-error bound
w.A = 0.10;                         % low-frequency relative-error bound
w.wB = 0.6;                         % required curvature-tracking bandwidth [rad/s]
w.wRef = 0.8;                       % operating-level reference bandwidth [rad/s]
w.dV = 0.05;                        % fast speed corrections [m/s]
w.dKappa = 0.15;                    % fast curvature corrections [1/m]
w.kappaFloor = 0.30;                % curvature-error normalisation floor [1/m]
cfg.muw = w;
cfg.mu.threshold = 1.05;            % certified set: M >= threshold (5% safety factor)

% ------------------------------------------------ envelope family (levels)
% Level l collects the vehicles whose low-frequency gain ratios
%       eta_c = g_c * alpha_c / gNom_c     (c = traction, turning)
% are at least etaMin(c, l+1).  The thresholds are those of a soil of
% softness fam.softness(l+1) driven by the weakest actuator, so level 0 is
% the whole identified family and the higher levels are nested inside it.
cfg.fam.softness = [1.00 0.60 0.35 0.15];
gHiF = [u.gV(2); u.gR(2)]; gLoF = [u.gV(1); u.gR(1)];
cfg.fam.etaMin = (gHiF - (gHiF - gLoF) .* cfg.fam.softness) * u.actGain(1) ./ p.gNom;
cfg.fam.etaMax = gHiF * u.actGain(2) ./ p.gNom;
cfg.fam.erode = 0.5;                % a level must hold over +-0.5 m of path [m]
cfg.fam.threshold = cfg.mu.threshold;   % one margin threshold for every level (all classes pass the closed-loop test with it)

% ------------------------------------------- online selection of the level
cfg.est.tauF = 1.0;                 % memory of the gain estimator [s]
cfg.est.infoMin = [0.15; 0.05];     % excitation needed for a valid estimate (sum of squared reference outputs)
cfg.est.eps = 0.01;                 % allowance for noise and transients (gain-ratio units)
cfg.est.slope = [0.015; 0.035];     % assumed bound on the gain-ratio slope along the path [1/m]
cfg.est.dDetect = 0.6;              % distance travelled over one estimator memory [m]
cfg.est.tUp = 0.4;                  % a higher level must be supported this long before it is used [s]
cfg.est.dTrust = 1.0;               % the current level is trusted this far ahead [m]

% ------------------------------------------------------------------- MPC
m.N = 15;                           % horizon (3 s)
m.qy = 20; m.qpsi = 5;              % stage weights on e_y, e_psi
m.qv = 4;                           % speed-tracking weight
m.rk = 1.0;                         % curvature deviation weight
m.rdv = 8; m.rdk = 4;               % increment weights
m.rhoM = 400;                       % margin (envelope) slack penalty
m.rhoC = 2000;                      % corridor slack penalty
m.eyMax = 0.50;                     % tracking corridor half-width [m]
m.aDec = 0.35;                      % planned deceleration for stops [m/s^2]
cfg.mpc = m;

cfg.pp.lookahead = 1.0;             % pure-pursuit look-ahead [m]

% ---------------------------------------------------------- hybrid modes
h.turnGain = 1.25;                  % k_psi [1/s]
h.turnRate = 0.50;                  % yaw-rate cap while turning in place [rad/s]
h.turnExit = deg2rad(4);            % turn-exit band
h.turnEnter = deg2rad(25);          % corner angle that triggers stop-and-turn
h.stopSpeed = 0.03;                 % |v| below which the robot is "stopped"
h.posTol = 0.06;                    % leg-end arrival tolerance [m]
h.creepDist = 0.40;                 % final approach at vMin before a stop [m]
h.dwell = 5.0;                      % dwell at each plant-row loop start [s]
cfg.hyb = h;

% ------------------------------------------------------------ farm mission
f.m2px = 10;                        % pixels per metre (alpha = 0.1 m/px)
f.rows = 20; f.cols = 24;           % corner-node grid
f.startNodes = [61 420];
f.objectiveNodes = [203 137 342 346 348 131 397 313 276 275 55 53 67 168 431];
f.cruise = [0.45 0.68];             % robot cruise speeds [m/s]
f.loopSpeed = [0.38 0.50];          % speed along plant-row operation loops
f.laneClearance = 1.8;              % operation-lane offset from the row [m]
f.headClearance = 1.8;              % headland offset from the row ends [m]
f.transitClearance = 0.6;           % minimum crop clearance of a transit segment [m]
f.filletRadius = 1.00;              % transit corner radius [m] (kappa = 1.0)
f.filletClearance = 1.00;           % minimum crop clearance of a fillet arc [m]
f.ds = 0.05;                        % path sampling [m]
cfg.farm = f;

% ---------------------------------------------------------- experiment sizes
if strcmp(mode, 'paper')
    cfg.exp.envSamples = 40;        % plants per (v,kappa) in envelope validation
    cfg.exp.mcDraws = 200;          % paired Monte Carlo draws per maneuver
    cfg.exp.paretoDraws = 100;
    cfg.exp.mcSoftDraws = 100;      % paired draws on homogeneous soft soil
    cfg.exp.farmDraws = 20;         % paired full-farm draws, mixed soil
    cfg.exp.farmSoftDraws = 10;     % paired full-farm draws, soft soil
else
    cfg.id.nSamples = 8;
    cfg.exp.envSamples = 10;
    cfg.exp.mcDraws = 12;
    cfg.exp.paretoDraws = 8;
    cfg.exp.mcSoftDraws = 8;
    cfg.exp.farmDraws = 2;
    cfg.exp.farmSoftDraws = 1;
end
cfg.exp.metricStart = 3.0;          % benchmark metrics exclude the first 3 m
cfg.exp.legStartDist = 1.5;         % 'after start' errors exclude this distance after every stop [m]
cfg.exp.paretoThresholds = [0.6 0.8 0.9 1.05 1.2 1.4];
cfg.exp.paretoScales = [1.0 0.9 0.8 0.7 0.6 0.5];
cfg.exp.tradeThresholds = [0.80 0.90 1.00 1.05 1.10 1.20 1.30];   % margin threshold of every level
cfg.exp.tradeScales = [1.00 0.95 0.90 0.85 0.80];           % scaling of the formula caps
cfg.exp.ablation = {'mpc', 'mpc_P', 'mpc_QJ', 'mpc_PQ', 'mpc_mu'};
cfg.exp.kickRate = 0.05;            % yaw-rate disturbance opposing a turn [rad/s] ('+kick' scenarios)
cfg.exp.gradSlope = 0.06;           % softness slope of the 'gradient' soil [1/m]
cfg.exp.outsideDrop = [0.10; 0.10];  % soil below the identified range: g_v = 0.70, g_r = 0.50

cellfun(@(d) localMkdir(d), {cfg.paths.results, cfg.paths.tables, ...
    cfg.paths.figures, cfg.paths.data});
end

function localMkdir(d)
if ~exist(d, 'dir'), mkdir(d); end
end
