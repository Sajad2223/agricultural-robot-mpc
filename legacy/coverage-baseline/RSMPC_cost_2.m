
function cost = RMPC_cost(x0, xf)
import casadi.*

T   = 0.1;   
N   = 20;    
sim_time = 10;
sim_steps = sim_time/T;

Q   = diag([10, 10, 1]);
R   = diag([1, 0.5]);
P   = Q;  

% Constraints
x_min     = -10;  x_max = 10;
y_min     = -10;  y_max = 10;
theta_min = -pi;  theta_max = pi;

v_min     = -1;   v_max = 1;
omega_min = -pi/4; omega_max = pi/4;

nx = 3; % [x; y; theta]
nu = 2; % [v; omega]

% Disturbance specification
noise_std = [0.05; 0.05; 0.02];

% Constraint tightening margins
delta_x = 0.15;
delta_y = 0.15;
delta_theta = 0.1;

tightened_x_min = x_min + delta_x;
tightened_x_max = x_max - delta_x;
tightened_y_min = y_min + delta_y;
tightened_y_max = y_max - delta_y;
tightened_theta_min = theta_min + delta_theta;
tightened_theta_max = theta_max - delta_theta;

%% Optimization
X = SX.sym('X', nx, N+1);
U = SX.sym('U', nu, N);

P_sym = SX.sym('P', nx + nx);
f = @(x,u) [ x(1) + T*u(1)*cos(x(3));
             x(2) + T*u(1)*sin(x(3));
             x(3) + T*u(2) ];

obj = 0; 
g   = [];  

g = [g; X(:,1) - P_sym(1:nx)];

for k = 1:N
    x_error = X(:,k) - P_sym(nx+1:2*nx);
    obj = obj + x_error'*Q*x_error + U(:,k)'*R*U(:,k);
    
    x_next = f(X(:,k), U(:,k));
    g = [g; X(:,k+1) - x_next];
    
    g = [g; X(1,k) - tightened_x_min; tightened_x_max - X(1,k)];
    g = [g; X(2,k) - tightened_y_min; tightened_y_max - X(2,k)];
    g = [g; X(3,k) - tightened_theta_min; tightened_theta_max - X(3,k)];
    
    % Control constraints
    g = [g; U(1,k) - v_min; v_max - U(1,k)];
    g = [g; U(2,k) - omega_min; omega_max - U(2,k)];
end

% Terminal cost
x_error = X(:,N+1) - P_sym(nx+1:2*nx);
obj = obj + x_error'*P*x_error;

% Terminal state constraints
g = [g; X(1,N+1) - tightened_x_min; tightened_x_max - X(1,N+1)];
g = [g; X(2,N+1) - tightened_y_min; tightened_y_max - X(2,N+1)];
g = [g; X(3,N+1) - tightened_theta_min; tightened_theta_max - X(3,N+1)];

%% NLP Setup
OPT_variables = [reshape(X, nx*(N+1), 1); reshape(U, nu*N, 1)];
nlp_prob = struct('f', obj, 'x', OPT_variables, 'g', g, 'p', P_sym);

opts = struct;
opts.ipopt.print_level = 0;
opts.print_time = 0;
opts.ipopt.max_iter = 200;

solver = nlpsol('solver','ipopt', nlp_prob, opts);

lbg = [];
ubg = [];

lbg = [lbg; zeros(nx,1)];
ubg = [ubg; zeros(nx,1)];

for k = 1:N
    lbg = [lbg; zeros(nx,1)];
    ubg = [ubg; zeros(nx,1)];
    
    % State constraints
    % x-coordinate:
    lbg = [lbg; 0; 0];
    ubg = [ubg; inf; inf];
    % y-coordinate:
    lbg = [lbg; 0; 0];
    ubg = [ubg; inf; inf];
    % theta:
    lbg = [lbg; 0; 0];
    ubg = [ubg; inf; inf];
    
    % Control constraints
    % v:
    lbg = [lbg; 0; 0];
    ubg = [ubg; inf; inf];
    % omega:
    lbg = [lbg; 0; 0];
    ubg = [ubg; inf; inf];
end

% Terminal state constraints (tightened) at k = N+1: 2 per coordinate (3*2 = 6 constraints)
lbg = [lbg; 0; 0; 0; 0; 0; 0];
ubg = [ubg; inf; inf; inf; inf; inf; inf];

%% Closed-Loop Simulation 
x_current = x0;%[0; 0; 0]; 
target    = xf;%[5; 5; 0];

% x_current = [0; 0; 0]; 
% target    = [5; 5; 0];

X_sim = x_current; 
U_sim = [];     

total_cost = 0;

x0_guess = zeros(nx*(N+1) + nu*N, 1);

for i = 1:sim_steps
    p_val = [x_current; target];
    
    sol = solver('x0', x0_guess, 'lbg', lbg, 'ubg', ubg, 'p', p_val);
    sol_value = full(sol.x);
    
    X_sol = reshape(sol_value(1:nx*(N+1)), nx, N+1);
    U_sol = reshape(sol_value(nx*(N+1)+1:end), nu, N);
    
    u_apply = U_sol(:,1);
    
    noise = noise_std .* randn(nx,1);
    x_next = [ x_current(1) + T*u_apply(1)*cos(x_current(3));
               x_current(2) + T*u_apply(1)*sin(x_current(3));
               x_current(3) + T*u_apply(2) ] + noise;
    
    stage_cost = (x_current - target)'*Q*(x_current - target) + u_apply'*R*u_apply;
    total_cost = total_cost + stage_cost;
    
    x_current = x_next;
    
    X_sim = [X_sim, x_current];
    U_sim = [U_sim, u_apply];
    
    X_guess = [X_sol(:,2:end), X_sol(:,end)];
    U_guess = [U_sol(:,2:end), U_sol(:,end)];
    x0_guess = [reshape(X_guess, nx*(N+1), 1); reshape(U_guess, nu*N, 1)];
end

terminal_cost = (x_current - target)'*P*(x_current - target);
total_cost = total_cost + terminal_cost;

%% Display the Computed Cost
disp('Total cost from x0 to target:')
disp(total_cost)

cost = total_cost;


% %% Plot the Closed-Loop Trajectory
% figure;
% plot(X_sim(1,:), X_sim(2,:), 'b-o','LineWidth',1.5);
% hold on;
% plot(target(1), target(2), 'rx','MarkerSize',10,'LineWidth',2);
% xlabel('x [m]');
% ylabel('y [m]');
% title('Closed-Loop Trajectory under RSMPC');
% legend('Trajectory','Target');
% grid on;
% 
% % Plot the Control Inputs
% figure;
% subplot(2,1,1); % Plotting v (linear velocity)
% plot(0:T:(sim_time-T), U_sim(1,:), 'b-o','LineWidth',1.5);
% xlabel('Time [s]');
% ylabel('Linear Velocity, v [m/s]');
% title('Control Input: Linear Velocity');
% grid on;
% 
% subplot(2,1,2); % Plotting omega (angular velocity)
% plot(0:T:(sim_time-T), U_sim(2,:), 'r-o','LineWidth',1.5);
% xlabel('Time [s]');
% ylabel('Angular Velocity, \omega [rad/s]');
% title('Control Input: Angular Velocity');
% grid on;

end