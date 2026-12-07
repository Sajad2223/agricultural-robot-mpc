%% nmpc_with_mu_inner_loop.m
% Outer NMPC with inner-loop μ-controller
clear; clc; close all;
import casadi.*;

%% ---------------- Global Settings ----------------
global Ts_MPC Ts_mu N simTime Tsim Q R v_min v_max w_min w_max goal
Ts_MPC = 0.2;    % NMPC sampling time [s]
Ts_mu  = 0.02;   % μ-controller sampling time [s]
N      = 10;     % prediction horizon
simTime = 25;    % total sim time [s]
Tsim   = simTime / Ts_MPC;

% Cost weights for NMPC
Q = diag([1, 1, 0.1]);
R = diag([0.1, 0.1]);

% Input constraints\ nv_min = 0;  v_max = 0.5;
w_min = -0.2; w_max = 0.2;

goal = [1.7; 5; pi/2];  % target waypoint

% Load and discretize μ-controller
load K_mu_robot.mat;          % continuous μ-controller Kmu
Kmu_d = c2d(Kmu, Ts_mu, 'zoh');
[A_c, B_c, C_c, D_c] = ssdata(Kmu_d);

%% --------------- Build CasADi NMPC Problem ----------------
x = SX.sym('x',3);  u = SX.sym('u',2);
% Discrete-time plant model for NMPC
x_next = [ x(1) + Ts_MPC*u(1)*cos(x(3));
           x(2) + Ts_MPC*u(1)*sin(x(3));
           x(3) + Ts_MPC*u(2)             ];
f_NMPC = Function('f_NMPC',{x,u},{x_next});

% Decision variables
X = SX.sym('X',3, N+1);
U = SX.sym('U',2, N);
P = SX.sym('P', 3 + 3*(N+1));  % initial state + reference path

obj = 0;  g = [];
% Initial deviation constraint
g = [g; X(:,1) - P(1:3)];

% Build objective over horizon
for k=1:N
    ref_k = P(3*k+1 : 3*k+3);
    obj = obj + (X(:,k) - ref_k)'*Q*(X(:,k)-ref_k) + U(:,k)'*R*U(:,k);
    x_next_k = f_NMPC(X(:,k), U(:,k));
    g = [g; X(:,k+1) - x_next_k];
end
% Terminal cost to last ref
ref_end = P(end-2:end);
obj = obj + (X(:,N+1) - ref_end)'*Q*(X(:,N+1) - ref_end);

% NLP setup
g_vars = [reshape(X,3*(N+1),1); reshape(U,2*N,1)];
prob = struct('f', obj, 'x', g_vars, 'g', g, 'p', P);
opts = struct; opts.ipopt.print_level = 0; opts.print_time = 0;
solver = nlpsol('solver','ipopt', prob, opts);

% Bounds
lbg = zeros(3*(N+1),1);  ubg = zeros(size(lbg));

% Input bounds
lbx = -inf(3*(N+1)+2*N,1);  ubx = inf(size(lbx));
for k=1:N
    idx = 3*(N+1) + 2*k - 1;
    lbx(idx)   = v_min;   ubx(idx)   = v_max;
    lbx(idx+1) = w_min;   ubx(idx+1) = w_max;
end

%% --------------- Simulation ----------------
x_act = [1.7;1;pi/2];  % initial plant state
xC    = zeros(size(A_c,1),1);  % μ-controller state

x_hist = x_act;  u_hist = [];
t_hist = 0;
x_meas = x_act;

for it = 1:Tsim
    % Prepare NMPC reference (constant waypoint)
    ref_path = repmat(goal,1,N+1);
    pval = [x_meas; ref_path(:)];
    init_guess = zeros(3*(N+1)+2*N,1);
    init_guess(1:3) = x_act;
    sol = solver('x0',init_guess,'lbx',lbx,'ubx',ubx,'lbg',lbg,'ubg',ubg,'p',pval);
    sol = full(sol.x);
    Uopt = reshape(sol(3*(N+1)+1:end),2,[]);
    u_nom = Uopt(:,1);

    % Inner μ-controller loop
    for j = 1:Ts_MPC/Ts_mu
        % Measurement with noise
        y_meas = x_act;  % assume perfect measurement here
        % Compute error
        e = goal - y_meas;
        % μ-controller update
        xC    = A_c*xC + B_c*e;
        u_mu  = C_c*xC + D_c*e;
        % Saturate
        u_appl = [ min(max(u_mu(1),v_min),v_max);
                   min(max(u_mu(2),w_min),w_max) ];
        % Step plant
        x_act = full(f_NMPC(x_act, u_appl));
        % Log
        x_hist = [x_hist x_act];
        u_hist = [u_hist u_appl];
        t_hist = [t_hist; it*Ts_MPC + (j-1)*Ts_mu];
    end
    % Update measurement for next NMPC
    x_meas = x_act;
end

%% --------------- Plot Results -------------
figure; subplot(2,1,1);
plot(x_hist(1,:), x_hist(2,:),'b-','LineWidth',1.5); hold on;
plot(goal(1), goal(2),'rx','MarkerSize',12,'LineWidth',2);
title('Trajectory'); xlabel('x'); ylabel('y'); grid on;

subplot(2,1,2);
stairs(t_hist, u_hist(1,:), 'r-'); hold on;
stairs(t_hist, u_hist(2,:), 'g-');
legend('v','\omega'); xlabel('time (s)'); ylabel('inputs'); grid on;