%% refined_musyn_robot_controller.m
% Refined + corrected version of your original script.
% Requirements: Robust Control Toolbox, Control System Toolbox, CasADi (optional).
clear; clc; close all;
import casadi.*     % only needed if you plan to use the CasADi symbolic parts below

%% --- nominal / uncertain parameters
v0_nom     = 1;
theta0_nom = pi;

% uncertain increments around nominal (requires Robust Control Toolbox)
dv     = ureal('dv',0,'Range',[-1 1]);
dtheta = ureal('dtheta',0,'Range',[-1 1]);

% nominal + uncertainty
v0     = v0_nom + dv;
theta0 = theta0_nom + dtheta;

s0 = sin(theta0_nom);
c0 = cos(theta0_nom);

%% --- uncertain LTI model (linearised around theta0_nom)
% Using first order small-angle approximations for the uncertain terms
A_unc = [ 0, 0, -v0*(sin(theta0_nom)+cos(theta0_nom)*dtheta);
          0, 0,  v0*(cos(theta0_nom)-sin(theta0_nom)*dtheta);
          0, 0,            0 ];
B_unc = [ (c0 - s0*dtheta),  0;
          (s0 + c0*dtheta),  0;
           0,                 1 ];

C_unc = eye(3);
D_unc = zeros(3,2);

% uncertain state-space
G_unc = uss(A_unc, B_unc, C_unc, D_unc);

%% --- performance / control effort weights
s = tf('s');
% Balanced
Wp_xy   = makeweight(20, 0.5, 0.05);   % for x and y states (tight-ish at low freq)
Wp_theta= makeweight(10, 1.0, 0.1);    % for heading: slightly lower DC demand, faster wc
Wu_v    = makeweight(0.5, 10, 50);     % penalize velocity actuation moderately at low freq
Wu_w    = makeweight(0.5, 10, 50);     % penalize angular actuation similarly

Wp = blkdiag(Wp_xy, Wp_xy, Wp_theta);
Wu = blkdiag(Wu_v, Wu_w);

% Conservative (less aggressive tracking, stronger control penalty)
Wp_xy    = makeweight(5, 0.5, 0.1);
Wp_theta = makeweight(3, 1.0, 0.2);

Wu_v = makeweight(2, 10, 100);
Wu_w = makeweight(2, 10, 100);

Wp = blkdiag(Wp_xy, Wp_xy, Wp_theta);
Wu = blkdiag(Wu_v, Wu_w);


% Wp_siso = makeweight(150, 0.5, 0.01);   % tuning: increase low-freq gain to speed tracking
% Wu_siso = makeweight(0.1, 10, 20);      % tuning: increase high-freq gain to reduce aggressiveness
% 
% Wp = blkdiag(Wp_siso, Wp_siso, Wp_siso);   % 3 outputs
% Wu = blkdiag(Wu_siso, Wu_siso);           % 2 control inputs

% augmented plant: inputs = [w ; u], outputs = [z ; y]
P_aug = augw(G_unc, Wp, Wu, []);       % augw(G,Wp,Wu,Wn) Wn left empty

%% --- D-K iteration (mu-synthesis)
nmeas = 3;   % measured outputs y = [x;y;theta] (these are the measured outputs in the plant)
nctrl = 2;   % control inputs u = [v;omega]

fprintf('\nRunning musyn ...\n');
[Kmu, muBound, DKinfo] = musyn(P_aug, nmeas, nctrl);
fprintf('   Best μ upper-bound: %.3f\n', muBound);
fprintf('   Controller continuous-time sampling time (Ts): %g\n', Kmu.Ts);
disp('Is controller stable?'); disp(isstable(Kmu));

%% --- Robustness checks
CL_unc = lft(P_aug, Kmu);  % closed-loop with uncertainty (interconnect)
disp('Is closed-loop (uncertain) stable?'); disp(isstable(CL_unc));

[stabmarg, destabunc, report] = robstab(CL_unc);
[stabMargin, ~] = robuststab(CL_unc);
[perfMargin, ~] = robustperf(CL_unc);
wcg = wcgain(CL_unc);

fprintf('   Robust-stability margin  : %.3f\n', stabMargin.LowerBound);
fprintf('   Robust-performance margin: %.3f\n', perfMargin.LowerBound);
fprintf('   Worst-case H-inf (wcgain) approx: %.3f\n', wcg);

%% --- Time-domain tests (discrete simulation with sampled plants)
Ts = 0.2;                 % sampling period
t_d = 0:Ts:50;            % discrete-time vector
Nsamp = 20;               % number of uncertainty samples to test

% sample augmented plant (for closed-loop step or free-response tests)
P_samp = usample(P_aug, Nsamp);

% initial pose-error (x,y,theta)
x0plant = [5; 0; 0];

% discretize controller (assume continuous Kmu)
Kd = c2d(Kmu, Ts, 'zoh');
[Ak, Bk, Ck, Dk] = ssdata(Kd);   % controller discrete matrices
Tk = Kd.Ts;

% get one sampled (discrete) plant to infer sizes
Gk = usample(G_unc, 1);
Gk_d = c2d(Gk, Ts, 'zoh');
Ad = Gk_d.A; Bd = Gk_d.B; Cd = Gk_d.C(1:3,:); Dd = Gk_d.D(1:3,:);

nX = size(Ad, 1);        % plant states (sampled)
nXC = size(Ak, 1);       % controller states

% preallocate storage
x_all  = zeros(nX, numel(t_d), Nsamp);
y_all  = zeros(3,   numel(t_d), Nsamp);
u_all  = zeros(2,   numel(t_d), Nsamp);    % control inputs [v; omega]

% covariance matrices (store variances on diagonal). Fix: square the vector BEFORE diag
con_cov  = diag([0.05, deg2rad(2)].^2);                % control noise covariance (2x2)
meas_cov = diag([0.05, 0.05, deg2rad(2)].^2);          % measurement / process noise covariance (3x3)

% Cholesky factors for drawing Gaussian noise
Lmeas = chol(meas_cov, 'lower');
Lcon  = chol(con_cov,  'lower');

%% --- Monte Carlo simulation (manual discrete-time loop)
for k = 1:Nsamp
    % sample a plant and discretize
    Gk   = usample(G_unc, 1);
    Gk_d = c2d(Gk, Ts, 'zoh');
    Ad = Gk_d.A; Bd = Gk_d.B; Cd = Gk_d.C(1:3,:); Dd = Gk_d.D(1:3,:);
    nX = size(Ad,1);
    
    % allocate per-sample
    x  = zeros(nX, numel(t_d));
    xC = zeros(nXC, numel(t_d));
    x(1:3,1) = x0plant;
    
    for i = 1:(numel(t_d)-1)
        % measurement from plant (with measurement noise)
        y = Cd * x(:,i) + Dd * [0;0];    % assume no direct feedthrough of exogenous w
        y = y + Lmeas * randn(3,1);      % additive measurement/process noise

        % tracking error (reference assumed zero pose-error)
        % e = -(y - desired) where desired = [5;0;0] used earlier (if you want different ref change here)
        desired = [5; 0; 0];
        e = -(y - desired);

        % controller one-step update (discrete)
        xC(:,i+1) = Ak * xC(:,i) + Bk * e;
        u = Ck * xC(:,i) + Dk * e;

        % optional actuator noise
        u = u + Lcon * randn(2,1);

        % saturate controls to feasible limits
        u = saturate(u, 0.5, pi/4);

        % store control input
        u_all(:,i,k) = u;

        % plant one-step
        x(:,i+1) = Ad * x(:,i) + Bd * u;
    end

    % store sample trajectories
    x_all(:,:,k) = x;
    y_all(:,:,k) = Cd * x;   % measured outputs over time for this sample
end

%% --- Plot states
figure('Name','States convergence (discrete, manual loop)');
stateLbl = {'x (m)', 'y (m)', '\theta (rad)'};
for s = 1:3
    subplot(3,1,s);
    hold on; grid on;
    for k = 1:Nsamp
        plot(t_d, squeeze(y_all(s,:,k)), 'LineWidth', 1.2);
    end
    ylabel(stateLbl{s});
    if s==1, title('States convergence (discrete, manual loop)'); end
    if s==3, xlabel('Time (s)'); end
end

%% --- Plot control inputs
figure('Name','Control Inputs');
uLbl = {'v (m/s)', '\omega (rad/s)'};
for s = 1:2
    subplot(2,1,s);
    hold on; grid on;
    for k = 1:Nsamp
        % plot only up to last computed step
        plot(t_d(1:end-1), squeeze(u_all(s,1:end-1,k)), 'LineWidth', 1.2);
    end
    ylabel(uLbl{s});
    if s==1, title('Control Inputs'); end
    if s==2, xlabel('Time (s)'); end
end

%% --- Discrete closed-loop free-response test (sample uncertain G, form closed-loop, discretize)
figure('Name','Pose-error convergence (discrete closed-loop)');
stateLbl = {'x (m)', 'y (m)', '\theta (rad)'};
for k = 1:Nsamp
    % sample plant, form continuous closed-loop and discretize
    Gk = usample(G_unc,1);
    CLc = feedback(Gk, Kmu);
    CLd = c2d(CLc, Ts, 'zoh');

    [Acl_d, ~, Ccl_d, ~] = ssdata(CLd);

    % simulate free response x[k+1] = Acl_d * x[k]
    nXcl = size(Acl_d,1);
    x = zeros(nXcl, numel(t_d));
    x(1:3,1) = x0plant;
    for i = 1:(numel(t_d)-1)
        x(:,i+1) = Acl_d * x(:,i);
    end
    y = Ccl_d * x;

    % plot the first 3 outputs (pose-error)
    for s = 1:3
        subplot(3,1,s); hold on; grid on;
        plot(t_d, y(s,:), 'LineWidth', 1.2);
        ylabel(stateLbl{s});
        if s==1, title('Pose-error convergence (discrete)'); end
        if s==3, xlabel('Time (s)'); end
    end
end

%% --- Save controller based on nominal heading
tolerance = 0.1;
if abs(theta0_nom - 0) < tolerance
    fname = 'K_mu_robot2_right.mat';
elseif abs(theta0_nom - pi/2) < tolerance
    fname = 'K_mu_robot2_up.mat';
elseif abs(theta0_nom - pi) < tolerance
    fname = 'K_mu_robot2_left.mat';
elseif abs(theta0_nom - 3*pi/2) < tolerance
    fname = 'K_mu_robot2_down.mat';
else
    fname = 'K_mu_robot.mat';
end
save(fname, 'Kmu');
fprintf('Controller saved to %s\n', fname);

%% --- Optional: CasADi nonlinear mapping (kept for reference)
% If you want to use CasADi to represent the continuous nonlinear robot dynamics:
% x_sym, y_sym and theta_sym are CasADi symbols; f is the mapping f(x,u).
x_sym = SX.sym('x'); y_sym = SX.sym('y'); theta_sym = SX.sym('theta');
states = [x_sym; y_sym; theta_sym];
v_sym = SX.sym('v'); omega_sym = SX.sym('omega');
controls = [v_sym; omega_sym];
rhs = [v_sym*cos(theta_sym); v_sym*sin(theta_sym); omega_sym];
f = Function('f', {states, controls}, {rhs});

%% --- Local functions (must come at end of script)
function u = saturate(u, v_max, omega_max)
    % elementwise saturation for 2x1 control vector [v; omega]
    u(1) = min(max(u(1), -v_max), v_max);
    u(2) = min(max(u(2), -omega_max), omega_max);
end
