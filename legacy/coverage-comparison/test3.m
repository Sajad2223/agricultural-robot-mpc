import casadi.*

%% Parameters
T = 0.1;      % sampling time
N = 20;       % prediction horizon
nx = 3;       % states: x, y, theta
nu = 2;       % controls: v, omega
Q = diag([10, 10, 1]);      % state cost
R = diag([1, 0.1]);         % input cost
sim_time = 10;           % total time [s]
steps = sim_time / T;    % number of MPC iterations
%% Define symbolic variables
x = SX.sym('x'); y = SX.sym('y'); theta = SX.sym('theta');
states = [x; y; theta];
v = SX.sym('v'); omega = SX.sym('omega');
controls = [v; omega];

%% System dynamics (discretized unicycle model)
xdot = [v*cos(theta);
        v*sin(theta);
        omega];

f = Function('f', {states, controls}, {xdot});

%% Discrete-time dynamics
X = states;
U = controls;
X_next = X + T * f(X, U);
f_discrete = Function('f_discrete', {X, U}, {X_next});

%% Optimization variables
opti = Opti();
X_var = opti.variable(nx, N+1);   % state trajectory
U_var = opti.variable(nu, N);     % control trajectory
X0 = opti.parameter(nx);          % initial state
X_ref = opti.parameter(nx, N+1);  % reference trajectory

%% Cost function
cost = 0;
for k = 1:N
    cost = cost + (X_var(:,k) - X_ref(:,k))' * Q * (X_var(:,k) - X_ref(:,k)) ...
                + U_var(:,k)' * R * U_var(:,k);
end
cost = cost + (X_var(:,N+1) - X_ref(:,N+1))' * Q * (X_var(:,N+1) - X_ref(:,N+1));
opti.minimize(cost);

%% Dynamics constraints
for k = 1:N
    x_next = f_discrete(X_var(:,k), U_var(:,k));
    opti.subject_to(X_var(:,k+1) == x_next);
end

%% Approximate chance constraints (tightened box constraints)
% Assume Gaussian noise ~ N(0, sigma^2) and tighten constraints based on quantile
sigma = [0.02; 0.02; 0.01];        % process noise std
epsilon = 0.01;                    % 99% confidence level
z_score = norminv(1 - epsilon);    % e.g., ≈ 2.33 for 99%

x_bounds = [-5 + z_score*sigma(1), 5 - z_score*sigma(1)];
y_bounds = [-5 + z_score*sigma(2), 5 - z_score*sigma(2)];
v_bounds = [0, 1];                 % [min, max]
omega_bounds = [-1, 1];

for k = 1:N+1
    opti.subject_to(x_bounds(1) <= X_var(1,k) <= x_bounds(2));
    opti.subject_to(y_bounds(1) <= X_var(2,k) <= y_bounds(2));
end

for k = 1:N
    opti.subject_to(v_bounds(1) <= U_var(1,k) <= v_bounds(2));
    opti.subject_to(omega_bounds(1) <= U_var(2,k) <= omega_bounds(2));
end

%% Initial condition
opti.subject_to(X_var(:,1) == X0);

%% Solver
opti.solver('ipopt');

%% Simulate a simple example
x_init = [0; 0; 0];
x_goal = [3; 3; pi/2];
x_current = x_init;
%% Simulation loop
X_ref_val = repmat(x_goal, 1, N+1);  % static reference
for k = 1:steps
    % Set values for current iteration
    opti.set_value(X0, x_current);
    opti.set_value(X_ref, X_ref_val);

    % Solve the MPC
    sol = opti.solve();
    
    % Get optimal control sequence and apply first input
    u_k = sol.value(U_var(:,1));
    x_next = full(f_discrete(x_current, u_k));  % deterministic version

    % Log and update
    X_log(:,k+1) = x_next;
    U_log(:,k) = u_k;
    x_current = x_next;
end

%% Plot
figure; hold on;
plot(X_log(1,:), X_log(2,:), 'b-o'); 
plot(x_goal(1), x_goal(2), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('x'); ylabel('y'); title('MPC Trajectory');
grid on; axis equal;




% opti.set_value(X0, x_init);
% opti.set_value(X_ref, X_ref_val);
% 
% 
% 
% 
% sol = opti.solve();
% 
% x_sol = sol.value(X_var);
% u_sol = sol.value(U_var);
% 
% %% Plot results
% figure; hold on;
% plot(x_sol(1,:), x_sol(2,:), 'b-o'); 
% plot(x_goal(1), x_goal(2), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
% xlabel('x'); ylabel('y');
% title('Stochastic MPC (tightened constraints)');
% grid on;
% axis equal;