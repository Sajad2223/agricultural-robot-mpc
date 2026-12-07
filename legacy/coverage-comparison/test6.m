% Define symbolic/nominal parameters for linearization
theta0_nom = 0;    % Nominal heading angle (rad)
v0_nom     = 1.0;  % Nominal forward velocity (m/s)

% Define uncertain deviations for theta0 and v0 (real, bounded uncertainty)
dtheta = ureal('dtheta', 0, 'Range', [-0.1, 0.1]);  % θ0 uncertainty (around 0 rad)
dv     = ureal('dv',     0, 'Range', [-0.1, 0.1]);  % v0 uncertainty (around 1 m/s)

% Nominal state-space matrices (at theta0_nom and v0_nom)
A_nom = [0, 0, -v0_nom * sin(theta0_nom);
         0, 0,  v0_nom * cos(theta0_nom);
         0, 0,  0];
B_nom = [cos(theta0_nom), 0;
         sin(theta0_nom), 0;
         0,               1];
C_nom = eye(3);
D_nom = zeros(3,2);

% Define perturbation matrices for uncertainty (partial derivatives)
% Partial derivatives of A w.rt theta0 and v0 at nominal (θ0_nom, v0_nom)
A_theta = [0, 0, -v0_nom * cos(theta0_nom);
           0, 0, -v0_nom * sin(theta0_nom);
           0, 0,  0];
A_v     = [0, 0, -sin(theta0_nom);
           0, 0,  cos(theta0_nom);
           0, 0,  0];
% Partial derivatives of B w.rt theta0 (B does not depend on v0 in this kinematic model)
B_theta = [-sin(theta0_nom), 0;
            cos(theta0_nom), 0;
            0,               0];
B_v     = zeros(3, 2);  % (no direct dependence of B on v0)

% Construct uncertain state-space matrices using affine combination
A_unc = A_nom + A_theta * dtheta + A_v * dv;
B_unc = B_nom + B_theta * dtheta + B_v * dv;
C_unc = C_nom;
D_unc = D_nom;

% Create the uncertain state-space model for the robot (P0)
P0 = uss(A_unc, B_unc, C_unc, D_unc);
P0.Name = 'NonholonomicRobot';
size(P0)
% >> 3 state(s), 2 input(s), 3 output(s)  (uncertain continuous-time state-space)

% Define performance weight for tracking error (Wp) and control effort (Wu)
% Wp: high gain at low freq (ensure small steady-state error), lower at high freq
Wp_siso = tf([1 10], [10 1]);   % (s + 10) / (10 s + 1)
Wp      = blkdiag(Wp_siso, Wp_siso, Wp_siso);  % Apply same weight to each state error
Wp.u = {'e(1)';'e(2)';'e(3)'};  % Name inputs as error signals
Wp.y = {'z1(1)';'z1(2)';'z1(3)'}; % Name outputs as weighted error (performance) signals

% Wu: weight on control effort (static gain)
wu_val = 0.5;                   % weight magnitude (tune as needed)
Wu     = ss(wu_val * eye(2));   % 2x2 static gain for two control inputs
Wu.u   = {'u(1)'; 'u(2)'};      % inputs (control signals)
Wu.y   = {'z2(1)'; 'z2(2)'};    % outputs (weighted control signals)

% Summation block for tracking error: e = ref - y
sum_e = sumblk('e = ref - y', 3);  % 3-channel vector subtraction

% Identity (pass-through) for control signal branching
Eye2       = ss(eye(2));
Eye2.u     = {'u_ext(1)'; 'u_ext(2)'};   % external control input
Eye2.y     = {'u(1)'; 'u(2)'};           % internal control node feeding plant/Wu

% Name I/O of P0 (uncertain plant)
P0.u = {'u(1)'; 'u(2)'};         % control inputs
P0.y = {'y(1)'; 'y(2)'; 'y(3)'}; % measured outputs (full state)

% Now connect all blocks to form the augmented plant P
% Define external inputs: reference (ref) and external control inputs (u_ext)
% Define outputs: performance outputs z1, z2, and measured outputs y
P = connect(P0, Wp, Wu, Eye2, sum_e, ...
            {'ref', 'u_ext(1)', 'u_ext(2)'}, ...
            {'z1(1)', 'z1(2)', 'z1(3)', 'z2(1)', 'z2(2)', 'y(1)', 'y(2)', 'y(3)'});
size(P)
% >> 6 state(s), 5 input(s), 8 output(s)  (uncertain continuous-time state-space)

n_meas = 3;   % number of measurement outputs (y) to controller
n_ctrl = 2;   % number of control outputs (u) from controller

% Perform mu-synthesis
% (This may take a few iterations; info details the process)
[K, muBound, info] = musyn(P, n_meas, n_ctrl);
disp(muBound)
disp(info.Stabilize)
% Report the achieved robust performance
disp('Upper bound on robust performance (mu):');
disp(muBound);
% For example, muBound might be ~1.2, meaning 20% above target (tune weights if needed).
%
% Optional: Use info to examine iteration details, singular values, etc.
% [K_dk, clp_dk, mu_dk] = dksyn(P, n_meas, n_ctrl);

% Close the loop (negative feedback) around the uncertain plant P0 and controller K
CL_unc = feedback(P0, K);  % closed-loop from P0 (with K), no external input (autonomous)

% Simulate the closed-loop response for an initial error in state.
x0 = [1; 1; 0];   % initial state error: 1m error in X and Y, 0 rad error in theta
t  = 0:0.1:5;     % simulation time vector 0 to 5 seconds

% Sample the uncertain closed-loop at specific uncertainty values for simulation:
% e.g., nominal (dtheta=0, dv=0), worst-case extremes, or random samples.
uncertaintyCases = [
    struct('dtheta', 0.0, 'dv', 0.0);   % nominal parameters
    struct('dtheta', 0.2, 'dv', 0.2);   % upper-bound parameters
    struct('dtheta', -0.2, 'dv', -0.2)  % lower-bound parameters
];
% Simulate each case
figure; hold on;
for i = 1:numel(uncertaintyCases)
    CL_i     = usubs(CL_unc, uncertaintyCases(i));
    nStates  = size(CL_i.A,1);           % total # of states (plant + controller)
    x0_cl    = zeros(nStates,1);         % init all states to zero
    x0_cl(1:3) = x0;                     % set only the plant‐error part
    [y_sim, t_sim] = initial(CL_i, x0_cl, t);
    plot(t_sim, y_sim(:,1), '--', t_sim, y_sim(:,2), '--');
    
end
% for i = 1:numel(uncertaintyCases)
%     % Substitute uncertainty values
%     CL_i = usubs(CL_unc, uncertaintyCases(i));
%     % Simulate free response from initial condition
%     [y_sim, t_sim] = initial(CL_i, x0, t);
%     plot(t_sim, y_sim(:,1), '--', t_sim, y_sim(:,2), '--'); 
%     % (Plotting X and Y states; use different line styles or colors for each case)
% end
xlabel('Time (s)'); ylabel('Position error (m)');
title('Closed-loop Response - Position Tracking');
% legend('X (nominal)', 'Y (nominal)', 'X (uncertain case1)', 'Y (uncertain case1)', ...);
hold off;

% Monte Carlo simulation for random uncertainty samples
numSamples = 5;
randUnc    = usample(CL_unc, numSamples);  % random samples of the closed‐loop

figure; hold on;
for i = 1:numSamples
    CL_i     = randUnc(:,:,i);
    nStates  = size(CL_i.A,1);           % total # of states (plant + controller)
    
    % Build a zero‐initial vector and insert your [1;1;0] in the plant slots
    x0_full      = zeros(nStates,1);
    x0_full(1:3) = x0;                   % x0 was [1;1;0]
    
    % Now the lengths match, so `initial` will work
    y_rand = initial(CL_i, x0_full, t);
    plot(t, y_rand(:,1), t, y_rand(:,2));
end
xlabel('Time (s)');
ylabel('Position error (m)');
title('Closed-loop Initial Response under Random Uncertainties');
grid on;
hold off;
