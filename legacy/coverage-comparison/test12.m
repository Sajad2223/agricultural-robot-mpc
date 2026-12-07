clear all
close all
clc
%%

import casadi.*
rng(1)
T = 0.2; %[s]
Ts_mu = 0.2;
N = 20; % prediction horizon
N_MHE_max = 15;
N_MHE = 1;%N_MHE_max;
rob_diam = 0.3;

v_max = 0.6; v_min = -v_max;
omega_max = pi/4; omega_min = -omega_max;

%% Loading controller
load K_mu_robot.mat       % gives continuous Kmu (µ‑synthesis controller)
Kd = c2d(Kmu, Ts_mu, 'zoh');
[Ak, Bk, Ck, Dk, Tk] = ssdata(Kd);   % Tk is the sampling time, should equal Ts

%% system  model
v0_nom     = 0.5;   
theta0_nom = 1*pi; 

dv     = ureal('dv',0,'Range',[-0.6  0.6]); 
dtheta = ureal('dtheta',0,'Range',[-0.2   0.2]);

% nominnal value + uncertain vlue
v0     = v0_nom + dv;
theta0 = theta0_nom + dtheta;

s0 = sin(theta0_nom);
c0 = cos(theta0_nom);

A_unc = [ 0, 0,  -v0_nom*s0*(1+dv)-v0_nom*c0*dtheta;
          0, 0,   v0_nom*c0*(1+dv)-v0_nom*s0*dtheta;
          0, 0,    0                        ];

% A_unc = [0, 0, -v0*sin(theta0)
%          0, 0, v0*cos(theta0)
%          0, 0, 0];

% % Uncertain linear model
% A_unc = [ 0 0    -v0 *(c0-s0*dtheta);    % -v0 sin(θ) ≈ -v0 θ
%               0 0     v0 *(s0+c0*dtheta);    % v0 cos(θ) ≈ v0
%               0 0     0 ];
          
B_unc = [ (c0-s0*dtheta)  0 ;
          (s0+c0*dtheta)  0 ;
           0  1 ];

% B_unc = [cos(theta0) 0
%          sin(theta0) 0
%          0 1];

C_unc = eye(3);
D_unc = zeros(3,2);

G_unc = uss(A_unc,B_unc,C_unc,D_unc);





%% MPC Setup
x = SX.sym('x'); y = SX.sym('y'); theta = SX.sym('theta');
states = [x;y;theta]; n_states = length(states);

v = SX.sym('v'); omega = SX.sym('omega');
controls = [v;omega]; n_controls = length(controls);
rhs_mpc = [v*cos(theta);v*sin(theta);omega]; % system r.h.s

f_mpc = Function('f',{states,controls},{rhs_mpc}); % nonlinear mapping function f(x,u)
U_mpc = SX.sym('U',n_controls,N); % Decision variables (controls)
P_mpc = SX.sym('P',n_states + n_states);

% parameters (which include at the initial state of the robot and the reference state)

X_mpc = SX.sym('X',n_states,(N+1));
% A vector that represents the states over the optimization problem.

obj_mpc = 0; % Objective function
g_mpc = [];  % constraints vector

Q_mpc = zeros(3,3); Q_mpc(1,1) = 1;Q_mpc(2,2) = 1;Q_mpc(3,3) = 0.1; % weighing matrices (states)
% Q_mpc = 10*Q_mpc;
Qt_mpc = 10*Q_mpc;
R_mpc = zeros(2,2); R_mpc(1,1) = 0.5; R_mpc(2,2) = 0.05; % weighing matrices (controls)

st_mpc  = X_mpc(:,1); % initial state
g_mpc = [g_mpc;st_mpc-P_mpc(1:3)]; % initial condition constraints
for k = 1:N
    st_mpc = X_mpc(:,k);  con = U_mpc(:,k);
    obj_mpc = obj_mpc+(st_mpc-P_mpc(4:6))'*Q_mpc*(st_mpc-P_mpc(4:6)) + con'*R_mpc*con; % calculate obj
    st_next = X_mpc(:,k+1);
    f_value = f_mpc(st_mpc,con);
    st_next_euler = st_mpc+ (T*f_value);
    g_mpc = [g_mpc;st_next-st_next_euler]; % compute constraints
end

% Terminal cost
k = N+1;
st_mpc = X_mpc(:,k); 
obj_mpc = obj_mpc+(st_mpc-P_mpc(4:6))'*Qt_mpc*(st_mpc-P_mpc(4:6));

% make the decision variable one column  vector
OPT_variables_mpc = [reshape(X_mpc,3*(N+1),1);reshape(U_mpc,2*N,1)];

nlp_prob_mpc = struct('f', obj_mpc, 'x', OPT_variables_mpc, 'g', g_mpc, 'p', P_mpc);

opts_mpc = struct;
opts_mpc.ipopt.max_iter = 2000;
opts_mpc.ipopt.print_level =0;%0,3
opts_mpc.print_time = 0;
opts_mpc.ipopt.acceptable_tol =1e-8;
opts_mpc.ipopt.acceptable_obj_change_tol = 1e-6;

solver_mpc = nlpsol('solver', 'ipopt', nlp_prob_mpc,opts_mpc);

args_mpc = struct;

args_mpc.lbg(1:3*(N+1)) = 0;
args_mpc.ubg(1:3*(N+1)) = 0;

args_mpc.lbx(1:3:3*(N+1),1) = -2; %state x lower bound
args_mpc.ubx(1:3:3*(N+1),1) = 2; %state x upper bound
args_mpc.lbx(2:3:3*(N+1),1) = -2; %state y lower bound
args_mpc.ubx(2:3:3*(N+1),1) = 2; %state y upper bound
args_mpc.lbx(3:3:3*(N+1),1) = -inf; %state theta lower bound
args_mpc.ubx(3:3:3*(N+1),1) = inf; %state theta upper bound

args_mpc.lbx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_min; %v lower bound
args_mpc.ubx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_max; %v upper bound
args_mpc.lbx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_min; %omega lower bound
args_mpc.ubx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_max; %omega upper bound

%% MHE Setup

% MHE Simulation loop starts here
%------------------------------------------

t0 = 0;
x0 = [5 ; 0 ; 0];    % initial condition.
xs = [1 ; 0 ; 0]; % Reference posture.


X_estimate = []; % X_estimate contains the MHE estimate of the states
U_estimate = []; % U_estimate contains the MHE estimate of the controls

U0_mhe = zeros(N_MHE,2);   % two control inputs for each robot
X0_mhe = zeros(N_MHE+1,3); % initialization of the states decision variables
X0_mhe = [x0';x0'];
t0 = 0;

xx(:,1) = x0; % xx contains the history of states
t(1) = t0;

u0 = zeros(N,2);        % two control inputs for each robot
X0 = repmat(x0,1,N+1)'; % initialization of the states decision variables

sim_tim = 50; % total sampling times

% Start MPC
mpciter = 1;
x_log = [];
u_log=[];

% x_log = [x_log; x0'; x0'];
% u_log= [u_log; [0,0]]; 
% the main simulaton loop... it works as long as the error is greater
% than 10^-6 and the number of mpc steps is less than its maximum
% value.


% preallocate
Nsamp = 1;
Ninner = round(T/Ts_mu);
nX  = size(c2d(usample(G_unc,1),Ts_mu,'zoh').A,1);   % plant states
nXC = size(Ak,1);                                  % controller states
xC = zeros(nXC, numel(0:T:sim_tim));

% 1) sample & discretize plant
Gk   = usample(G_unc,1);
Gk_d = c2d(Gk, Ts_mu, 'zoh');
Ad = Gk_d.A;  Bd = Gk_d.B;  Cd = Gk_d.C(1:3,:);  Dd = Gk_d.D(1:3,:);

% 2) init states
% t_d = sim_tim/T;
% x_mu  = zeros(nX,  numel(t_d));
% xC = zeros(nXC, numel(t_d));
x_mu(1:3,1) = x0;   


tic
while(norm((x0-xs),2) > 0.05 && mpciter < sim_tim / T)

        args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % initial value of the optimization variables
        args_mpc.x0  = [reshape(X0',3*(N+1),1);reshape(u0',2*N,1)];
        sol_mpc = solver_mpc('x0', args_mpc.x0, 'lbx', args_mpc.lbx, 'ubx', args_mpc.ubx,...
            'lbg', args_mpc.lbg, 'ubg', args_mpc.ubg,'p',args_mpc.p);
        u_mpc = reshape(full(sol_mpc.x(3*(N+1)+1:end))',2,N)'; % get controls only from the solution
        % x_log(:,1:3,mpciter+1)= reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY

        
        t(mpciter+1) = t0;
        % Apply the control and shift the solution
        [t0, x_nom, u0] = shift(T, t0, x0, u_mpc,f_mpc);
        
        e = -(x0-x_nom);
        
        % controller one‐step
        xC(:,mpciter+1) = Ak*xC(:,mpciter) + Bk*e;
        u_mu         = Ck*xC(:,mpciter+1) + Dk*e;
        u0(1,:) = u_mu;
        [t0, x0, u0] = shift(T, t0, x0, u0,f_mpc);
        x_log = [x_log; x0'];
        xx(:,mpciter+2) = x0;
        X0 = reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        % Shift trajectory to initialize the next step
        X0 = [X0(2:end,:);X0(end,:)];
        mpciter
        mpciter = mpciter + 1;
        u_log= [u_log ; u_mpc(1,:)];

    
end;
toc

%% Plot Results (MPC only — without MHE)
% --------------------------------------

% Build time vector for controls and states
N_iter = size(u_log,1);       % Number of control steps
t_vec = (0:N_iter-1)' * T;    % Time vector for plotting

% Plot control inputs (v and omega)
figure(1); clf;

subplot(2,1,1);
plot(t_vec, u_log(:,1), 'b-', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('v [m/s]');
title('Control Input: Linear Velocity (v)');
grid on;

subplot(2,1,2);
plot(t_vec, u_log(:,2), 'r-', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title('Control Input: Angular Velocity (\omega)');
grid on;

% Plot states (x, y, theta)
t_state = (1:size(x_log,1))' * T;  % Time vector for state logs (starts from T)

figure(2); clf;

subplot(3,1,1);
plot(t_state, x_log(:,1), 'b-', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('x [m]');
title('State: x-position');
grid on;

subplot(3,1,2);
plot(t_state, x_log(:,2), 'g-', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('y [m]');
title('State: y-position');
grid on;

subplot(3,1,3);
plot(t_state, x_log(:,3), 'm-', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\theta [rad]');
title('State: Heading Angle (\theta)');
grid on;

% Optional: Plot trajectory (x vs y)
figure(3); clf;
plot(x_log(:,1), x_log(:,2), 'k-', 'LineWidth', 2); hold on;
plot(xs(1), xs(2), 'ro', 'MarkerSize', 10, 'LineWidth', 2); % goal
xlabel('x [m]');
ylabel('y [m]');
title('Robot Trajectory');
grid on;
axis equal;
legend('Trajectory', 'Goal');



% 
% %% ========================================================================
% %  After the main simulation loop (i.e. right after "toc"), add:
% 
% % (1) Build time vectors & align true vs. estimated controls
% % -----------------------------------------------------------
% % U_estimate has one row per iteration (N_iter × 2),
% % whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
% %
% % Let N_iter = number of rows in U_estimate
% N_iter = size(U_estimate, 1);
% 
% % Build a time vector for each “control step.”  If your sampling time is T,
% % and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
% t_ctrl = (1:N_iter)' * T;  
% %
% % Extract the “true” controls that correspond to each iteration:
% %  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
% % So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
% u_true  = u_log(2 : N_iter+1, :);   % size = [N_iter × 2]
% u_est   = U_estimate;               % size = [N_iter × 2]
% 
% 
% % (2) Plot controls in one figure with 2 subplots
% % ------------------------------------------------
% figure(1); clf;
% 
% % Subplot 1: linear velocity v
% subplot(2,1,1);
% plot(t_ctrl, u_true(:,1),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
% xlabel('Time [s]');
% ylabel('v [m/s]');
% legend('u\_log (true)','U\_estimate','Location','best');
% title('Control → linear velocity v');
% grid on;
% 
% % Subplot 2: angular velocity ω
% subplot(2,1,2);
% plot(t_ctrl, u_true(:,2),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
% xlabel('Time [s]');
% ylabel('\omega [rad/s]');
% legend('u\_log (true)','U\_estimate','Location','best');
% title('Control → angular velocity \omega');
% grid on;
% 
% 
% % (3) Build time vectors & align true vs. estimated states
% % ---------------------------------------------------------
% % X_estimate has one row per iteration (N_iter × 3).  x_log has one extra
% % initial row (actually x_log(1,:) == x_log(2,:) == initial state).  So
% % the “true” state at iteration i is stored in x_log(i+1,:).
% %
% % Build t_state = (1:N_iter)*T
% t_state = (1:N_iter)' * T;
% 
% % Extract the “true” state rows from x_log:
% x_true = x_log(2 : N_iter+1, :);    % size = [N_iter × 3]
% x_est  = X_estimate;                % size = [N_iter × 3]
% 
% 
% % (4) Plot states in a second figure with 3 subplots
% % ----------------------------------------------------
% figure(2); clf;
% 
% % Subplot 1: x‐position
% subplot(3,1,1);
% plot(t_state, x_true(:,1),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_state, x_est(:,1),     'r--',  'LineWidth', 1.5);
% xlabel('Time [s]');
% ylabel('x [m]');
% legend('x\_log (true)','X\_estimate','Location','best');
% title('State → x position');
% grid on;
% 
% % Subplot 2: y‐position
% subplot(3,1,2);
% plot(t_state, x_true(:,2),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_state, x_est(:,2),     'r--',  'LineWidth', 1.5);
% xlabel('Time [s]');
% ylabel('y [m]');
% legend('x\_log (true)','X\_estimate','Location','best');
% title('State → y position');
% grid on;
% 
% % Subplot 3: theta (heading)
% subplot(3,1,3);
% plot(t_state, x_true(:,3),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_state, x_est(:,3),     'r--',  'LineWidth', 1.5);
% xlabel('Time [s]');
% ylabel('\theta [rad]');
% legend('x\_log (true)','X\_estimate','Location','best');
% title('State → heading \theta');
% grid on;
% 
% %% ========================================================================
% % End of plotting blocks