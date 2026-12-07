%% Tube‐Based Robust Stochastic MPC using CasADi in MATLAB
% This script implements an MPC for a linearized nonholonomic (unicycle) robot
% using a tube–based strategy. The parameter vector for the MPC includes both
% the current state and a flattened reference trajectory.
%
% The dynamics are linearized about theta0 = 0:
%   x_dot     = v (here represented by the velocity deviation)
%   y_dot     = v0*theta  (for a given v0)
%   theta_dot = omega
%
% In discrete–time, the model is:
%   x_{k+1} = A*x_k + B*u_k,
% where:
%   A = [0  0   0;   0  0  v0;   0  0  0]
%   B = [1  0;      0  0;      0  1]

import casadi.*

%% 1. Setup Model & Parameters

% Sampling time and prediction horizon
Ts = 0.1;      % Sampling time [s]
N  = 10;       % Prediction horizon

% Constant forward velocity used in linearization:
v0 = 1.0;

% Define the continuous–time linearized dynamics matrices (about theta0 = 0)
A = [0, 0, 0;
     0, 0, v0;
     0, 0, 0];
B = [1, 0;
     0, 0;
     0, 1];

nx = size(A,1);   % Number of states (3: x, y, theta)
nu = size(B,2);   % Number of inputs (2: v, omega)

% Cost matrices: (tracking costs will penalize deviation from a reference)
Q = diag([10, 10, 1]);      % State tracking cost
Ru = diag([1, 1]);          % Input cost
P_cost = Q;                 % Terminal cost

% Original state and input constraints:
x_min = [-2; -2; -pi/4];
x_max = [ 2;  2;  pi/4];
u_min = [-1; -pi/4];
u_max = [ 1;  pi/4];

% For tube–based robust MPC, we "tighten" the constraints by a margin (here fixed)
delta_state = 0.1;
delta_input = 0.05;

% Tightened constraints for the nominal optimization:
x_min_t = x_min + delta_state;
x_max_t = x_max - delta_state;
u_min_t = u_min + delta_input;
u_max_t = u_max - delta_input;

%% 2. MPC Optimization Problem Formulation with CasADi

% Decision variables: the predicted state trajectory X and input trajectory U.
% X is of size nx x (N+1) and U is of size nu x N.
X = SX.sym('X', nx, N+1);
U = SX.sym('U', nu, N);

% Parameter vector P:
%   First 3 entries: current state (x0)
%   Next 3*(N+1) entries: reference trajectory (flattened, assumed column–wise)
P = SX.sym('P', 3 + 3*(N+1));
x0_param = P(1:3);
% Cast dimensions to int32 (3 and N+1 become integers)
ref_traj = reshape(P(4:end), int32(3), int32(N+1));  % <-- modified

% Build the cost function and constraints:
objective = 0;
g = [];

% 2.1. Initial condition constraint: ensure the first state is equal to the measured state.
g = [g; X(:,1) - x0_param];

% 2.2. Loop over the prediction horizon to build dynamics constraints and stage cost.
for k = 1:N
    % Stage cost: tracking error and control effort
    objective = objective + (X(:,k) - ref_traj(:,k))' * Q * (X(:,k) - ref_traj(:,k)) ...
                            + U(:,k)' * Ru * U(:,k);
    % Dynamics constraint: x_{k+1} = A*x_k + B*u_k
    x_next = A * X(:,k) + B * U(:,k);
    g = [g; X(:,k+1) - x_next];
end
% Terminal cost for the last state (tracking error)
objective = objective + (X(:,N+1) - ref_traj(:,N+1))' * P_cost * (X(:,N+1) - ref_traj(:,N+1));

% Decision variable vector: stack X and U.
% Explicitly reshape using int32 for the dimensions.
z = [reshape(X, int32((N+1)*nx), 1); reshape(U, int32(N*nu), 1)];  % <-- modified

% Set equality constraints for dynamics and initial condition: g == 0.
lbg = zeros(size(g));
ubg = zeros(size(g));

% 2.3. Define variable bounds. We use the tightened constraints:
nX = (N+1)*nx;
nU = N*nu;
lbX = repmat(x_min_t, N+1, 1);
ubX = repmat(x_max_t, N+1, 1);
lbU = repmat(u_min_t, N, 1);
ubU = repmat(u_max_t, N, 1);
lbz = [lbX; lbU];
ubz = [ubX; ubU];

% Formulate the NLP
nlp = struct('x', z, 'f', objective, 'g', g, 'p', P);
opts.ipopt.print_level = 0;
opts.print_time = false;
solver = nlpsol('solver', 'ipopt', nlp, opts);

%% 3. Ancillary Feedback Controller Design
% For the error dynamics: e(k+1) = (A+B*K)*e(k) + w(k)
% Here we compute an LQR gain (which is a proxy for designing a robust K).
[Klqr,~,~] = lqr(A, B, Q, Ru);
K = Klqr;  % Ancillary gain (ensure (A+B*K) is stable in discrete time)

%% 4. Simulation Setup

% Define simulation parameters
Tsim = 20;         % Number of simulation steps
x_actual = [0; 0; 0];  % Initial actual state
% Define a constant reference trajectory over the horizon:
% Here, we want to track the state [1; 1; 0] at every prediction step.
ref = repmat([1; 1; 0], 1, N+1);

% Define input limits (for the robust control after correction)
v_min = u_min(1); v_max = u_max(1);
omega_min = u_min(2); omega_max = u_max(2);

% Initialize history arrays for plotting:
x_history = x_actual;
u_history = [];
x_nom_hist = x_actual;  % To store the first nominal state from each MPC solve

% Define the plant dynamics function f (discrete-time)
f = @(x, u) A*x + B*u;

%% 5. Closed-Loop Simulation Loop using Provided Code Snippet

for t = 1:Tsim
    % Build parameter vector:
    %   first 3 entries: current actual state,
    %   next 3*(N+1): flattened reference trajectory.
    P_val = [x_actual; reshape(ref, int32(3*(N+1)), 1)];  % <-- ensure integer dims if needed
    
    % Provide an initial guess for the decision variables:
    %   We initialize with the current state for all positions and zeros for controls.
    X0_guess = repmat(x_actual, 1, N+1);
    U0_guess = zeros(nu, N);
    init_guess = [reshape(X0_guess, int32(numel(X0_guess)), 1); reshape(U0_guess, int32(numel(U0_guess)), 1)];  % <-- modified
    
    sol = solver('x0', init_guess, 'lbx', lbz, 'ubx', ubz, ...
        'lbg', lbg, 'ubg', ubg, 'p', P_val);
    sol_value = full(sol.x);
    
    % Extract the predicted state and input trajectories:
    X_sol = reshape(sol_value(1:nX), int32(nx), int32(N+1));  % <-- modified
    U_sol = reshape(sol_value(nX+1:end), int32(nu), int32(N));  % <-- modified
    
    % The first predicted state is the nominal state at the current time.
    x_nom = X_sol(:,1);
    x_nom_hist = [x_nom_hist, x_nom];
    
    % Compute the robust control correction based on the error: e = x_actual - x_nom.
    % The overall control applied is: u = u_nom + K*(x_actual - x_nom)
    u_nom = U_sol(:,1);
    u_applied = u_nom + K*(x_actual - x_nom);
    
    % Saturate the control input within the physical bounds:
    u_applied(1) = min(max(u_applied(1), v_min), v_max);
    u_applied(2) = min(max(u_applied(2), omega_min), omega_max);
    
    % Simulate the actual dynamics (with additive stochastic noise)
    noise = 0.1 * randn(nx,1);
    x_actual = f(x_actual, u_applied) + noise;
    
    % Store trajectories
    x_history = [x_history, x_actual];
    u_history = [u_history, u_applied];
end

%% 6. Plot the Results

time_vec = 0:Ts:(Tsim*Ts);

% Plot the trajectory of the robot.
figure;
plot(x_history(1,:), x_history(2,:), 'b-o','LineWidth',1.5); hold on;
plot(x_nom_hist(1,:), x_nom_hist(2,:), 'r--','LineWidth',1.5);
xlabel('x [m]'); ylabel('y [m]');
legend('Actual Trajectory','Nominal Trajectory');
title('Trajectory of the Nonholonomic Robot');
grid on;

% Plot the control inputs over time.
figure;
subplot(2,1,1);
stairs(time_vec(1:end-1), u_history(1,:), 'LineWidth',1.5);
ylabel('v [m/s]'); title('Control Input: v');
grid on;
subplot(2,1,2);
stairs(time_vec(1:end-1), u_history(2,:), 'LineWidth',1.5);
ylabel('\omega [rad/s]'); xlabel('Time [s]');
title('Control Input: \omega');
grid on;