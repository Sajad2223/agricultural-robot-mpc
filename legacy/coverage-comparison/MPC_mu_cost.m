
% close all
% clear
% clc

%%
function [cost, x_log,u_log] = MPC_mu_cost(x0, xs, robot_number, mode)
import casadi.*
rng(1)
T = 0.2; %[s]
N = 10; % prediction horizon
N_MHE_max = 15;
N_MHE = 1;%N_MHE_max;
rob_diam = 0.3;
sim_tim = 70; % total sampling times
t0 = 0;

load point2.txt
% prev_node = 21;
% current_node = 22;
% x0 = [1.65; 0.9;pi/2];%[point2(prev_node,1); point2(prev_node,2); pi/2];
% xs = [1.6; 6.2; pi/2];%[point2(current_node,1); point2(current_node,2); pi/2];

% x0 = [point2(prev_node,1)/10; point2(prev_node,2)/10; pi/2];
% xs = [point2(current_node,1)/10; point2(current_node,2)/10; pi/2];


% Compute angle from point 1 to point 2
theta = atan2(xs(2) - x0(2), xs(1) - x0(1));  % Angle in radians
theta_deg = rad2deg(theta)

% angles = [0, pi/2, pi, 1.5*pi, -pi/2, -pi];
% [~, idx] = min(abs(angles - xs(3)));  % find closest angle
% 
% x0(3) = theta; 
% xs(3) = angles(idx);

% robot_number = 2;
con_cov = diag([0.2 deg2rad(2)]).^2;
% con_cov = diag([0 0]).^2;

meas_cov = diag([0.05 0.05 deg2rad(2)]).^2;
% meas_cov = diag([0.0 0.0 deg2rad(0)]).^2;
% meas_cov = diag([0.01 0.01 10e-10]).^2;
if robot_number ==1
    v_max = 1; v_min = -v_max;
    omega_max = pi/4; omega_min = -omega_max;
elseif robot_number==2
    v_max = 2.5; v_min = -v_max;
    omega_max = pi/4; omega_min = -omega_max;
end

xmin = [min(x0(1), xs(1))-0.1; min(x0(2), xs(2))-0.1; min(x0(3), xs(3))-pi/20];
xmax = [max(x0(1), xs(1))+0.1; max(x0(2), xs(2))+0.1; max(x0(3), xs(3))+pi/20];

% xmin = [-inf;-inf;-inf];
% xmax = [+inf;+inf;+inf];


tol = 0.5;
No_mu_controller =0;

%% Loading controller   
% if abs(x0(3)-xs(3))<tol
%     switch true
%             % if the third state matches the set‐point orientation
%             case abs(x0(3)) < tol
%                 fname = sprintf('K_mu_robot%d_right.mat', robot_number);
% 
%             case abs(x0(3) - pi/2) < tol
%                 fname = sprintf('K_mu_robot%d_up.mat', robot_number);
% 
%             case abs(x0(3) - pi) < tol || abs(x0(3) + pi) < tol
%                 fname = sprintf('K_mu_robot%d_left.mat', robot_number);
% 
%             case abs(x0(3) - 1.5*pi) < tol || abs(x0(3) + 0.5*pi) < tol
%                 fname = sprintf('K_mu_robot%d_down.mat', robot_number);
% 
%             % (optional) catch anything you didn’t anticipate
%             otherwise
%                     error('Unexpected orientation: x0(3)=%.4f, xs(3)=%.4f', x0(3), xs(3));
%     end
%     load(fname);
%     Kd = c2d(Kmu, T, 'zoh');
%     [Ak, Bk, Ck, Dk, Tk] = ssdata(Kd);   % Tk is the sampling time, should equal Ts
%     nXC = size(Ak,1);                    % controller states
%     xC = zeros(nXC, numel(0:T:sim_tim));
% % 
% % else
% %     No_mu_controller =1;
% end
fname = sprintf('K_mu_robot%d_right.mat', 1);
load(fname);
Kd = c2d(Kmu, T, 'zoh');
[Ak, Bk, Ck, Dk, Tk] = ssdata(Kd);   % Tk is the sampling time, should equal Ts
nXC = size(Ak,1);                    % controller states
xC = zeros(nXC, numel(0:T:sim_tim));
if ~No_mu_controller % x0(3) != xs(3)
    %% MPC Setup
x = SX.sym('x'); y = SX.sym('y'); theta = SX.sym('theta');
states = [x;y;theta]; n_states = length(states);

v = SX.sym('v'); omega = SX.sym('omega');
controls = [v;omega]; n_controls = length(controls);
rhs_mpc = [v*cos(theta);v*sin(theta);omega]; % system r.h.s

f_mpc = Function('f',{states,controls},{rhs_mpc}); % nonlinear mapping function f(x,u)
U_mpc = SX.sym('U',n_controls,N); % Decision variables (controls)++
P_mpc = SX.sym('P',n_states + n_states);

% parameters (which include at the initial state of the robot and the reference state)

X_mpc = SX.sym('X',n_states,(N+1));
% A vector that represents the states over the optimization problem.

obj_mpc = 0; % Objective function
g_mpc = [];  % constraints vector

Q_mpc = diag([2 1 1]);
Qt_mpc = 10*Q_mpc;
R_mpc = 3*diag([10 5]);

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

% args_mpc.lbx(1:3:3*(N+1),1) = -inf; %state x lower bound
% args_mpc.ubx(1:3:3*(N+1),1) = inf; %state x upper bound
% args_mpc.lbx(2:3:3*(N+1),1) = -inf; %state y lower bound
% args_mpc.ubx(2:3:3*(N+1),1) = inf; %state y upper bound
% args_mpc.lbx(3:3:3*(N+1),1) = -inf; %state theta lower bound
% args_mpc.ubx(3:3:3*(N+1),1) = inf; %state theta upper bound

args_mpc.lbx(1:3:3*(N+1),1) = xmin(1); %state x lower bound
args_mpc.ubx(1:3:3*(N+1),1) = xmax(1); %state x upper bound
args_mpc.lbx(2:3:3*(N+1),1) = xmin(2); %state y lower bound
args_mpc.ubx(2:3:3*(N+1),1) = xmax(2); %state y upper bound
args_mpc.lbx(3:3:3*(N+1),1) = xmin(3); %state theta lower bound
args_mpc.ubx(3:3:3*(N+1),1) = xmax(3); %state theta upper bound


args_mpc.lbx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_min; %v lower bound
args_mpc.ubx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_max; %v upper bound
args_mpc.lbx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_min; %omega lower bound
args_mpc.ubx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_max; %omega upper bound


% x_nom_log = zeros(sim_tim/T+1, 3);
x_nom_log = [];
x_nom_log= [x_nom_log; x0'];    % at t = 0, the nominal = initial state

t0 = 0;

xx(:,1) = x0; % xx contains the history of states
t(1) = t0;

u0 = zeros(N,2);        % two control inputs for each robot
X0 = repmat(x0,1,N+1)'; % initialization of the states decision variables



% Start MPC
mpciter = 0;
x_log = [];
u_log=[];
x_meas  = [];
u_log_nom = [];

x_log = [x_log; x0'];
x_meas = [x_meas; x0'];
stage_cost = 0;
total_cost = 0;
x_init = x0;
% (x_actual - xf)'*Q*(x_actual - xf) + u_appl'*R*u_appl;

% the main simulaton loop... it works as long as the error is greater
% than 10^-6 and the number of mpc steps is less than its maximum
% value.
%{
tic
Robust_NMPC = 0;
% while(norm(x0(1:2) - xs(1:2), 2) > 1.5 && mpciter < sim_tim / T)
while(norm((x0-xs),2) > 0.05 && mpciter < sim_tim / T)
    
  % while(mpciter < sim_tim / T)
        % x0 = x0 + sqrt(meas_cov)*randn(3,1);
        args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % initial value of the optimization variables
        args_mpc.x0  = [reshape(X0',3*(N+1),1);reshape(u0',2*N,1)];
        sol_mpc = solver_mpc('x0', args_mpc.x0, 'lbx', args_mpc.lbx, 'ubx', args_mpc.ubx,...
            'lbg', args_mpc.lbg, 'ubg', args_mpc.ubg,'p',args_mpc.p);
        u_mpc = reshape(full(sol_mpc.x(3*(N+1)+1:end))',2,N)'; % get controls only from the solution
        % x_log(:,1:3,mpciter+1)= reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        
        % u_log= [u_log ; u_mpc(1,:)];
        t(mpciter+1) = t0;
        
        % Apply the control and shift the solution
        [t0, x_nom, u0] = shift(T, t0, x0, u_mpc,f_mpc);
        

        if Robust_NMPC
            % x_nom_log(mpciter+2, :) = x_nom';
            x_nom_log = [x_nom_log; x_nom'];
            u_log_nom = [u_log_nom; u0(1,:)];
            % mu controller
            y = x0+ sqrt(meas_cov)*randn(3,1);
            x_meas = [x_meas; y'];
            e = -(y-x0);
            % e = -(y-xs);
            % controller one‐step
            xC(:,mpciter+2) = Ak*xC(:,mpciter+1) + Bk*e;
            u_mu = Ck*xC(:,mpciter+1) + Dk*e;
            u_mu(1) = min(max(u_mu(1),v_min),v_max);
            u_mu(2) = min(max(u_mu(2),omega_min),omega_max);
            u0(1,:) = u_mu'+u_mpc(1,:) + (con_cov*randn(2,1))';
            u_log= [u_log ; u0(1,:) ];
            stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u0(1,:)*R_mpc*u0(1,:)';
            total_cost = total_cost + stage_cost;
            [t0, x0, u0] = shift(T, t0, x0, u0,f_mpc);
            
            u_log2 = [u_log ; u_mu' + u_mpc(1,:)];

        else
            u0(1,:) = u_mpc(1,:)+ (con_cov*randn(2,1))';
            u_log= [u_log ; u0(1,:)];
            stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u0(1,:)*R_mpc*u0(1,:)';
            total_cost = total_cost + stage_cost;
            [t0, x0, u0] = shift(T, t0, x0, u0,f_mpc);
            x0 = x0+ sqrt(meas_cov)*randn(3,1);
            x_meas = [x_meas; x0'];
            
        end
        

        
        x_log = [x_log; x0'];
       
        xx(:,mpciter+2) = x0;
        X0 = reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        % Shift trajectory to initialize the next step
        X0 = [X0(2:end,:);X0(end,:)];

        mpciter
        mpciter = mpciter + 1;

  end
toc


cost = total_cost;
%}
%{
        %% ========================================================================
        %  After the main simulation loop (i.e. right after "toc"), add:
        % -- Create figure with IEEE single‐column dimensions (3.5″ × 2.5″) --
        states_fig = figure;
        % states_fig.Units           = 'inches';
        % states_fig.Position        = [1 1 3.5 2.5];    % [left bottom width height]
        % states_fig.PaperPositionMode = 'auto';
        
        % Common formatting for all axes
        fs     = 12;       % font size
        lw     = 1.5;       % line width
        mkrSz  = 4;       % marker size if needed
        % Example colors
        col1 = [0.00, 0.45, 0.74];   % blue
        col2 = [0.85, 0.33, 0.10];   % orange
        
        %% Build t_state as you already do:
        t_state = (0:size(x_log,1)-1)' * T;
        
        %% Now plot both together:
        hold on
        % Subplot 1: x‐position
        subplot(3,1,1);
        ax1 = plot(t_state, x_log(:,1),  'color',  col1,  'LineWidth', lw); hold on;
        % plot(t_state, x_nom_log(:,1),'r--', 'LineWidth', 1.5);
        % xlabel('Time [s]');
        ylabel('$x(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        
        % Subplot 2: y‐position
        subplot(3,1,2);
        ax2 = plot(t_state, x_log(:,2),  'color',  col1,  'LineWidth', lw); hold on;
        ylabel('$y(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});
        grid on;
        
        % Subplot 3: theta (heading)
        subplot(3,1,3);
        ax3 = plot(t_state, x_log(:,3),  'color',  col1,  'LineWidth', lw); hold on;
        ylabel('$\theta(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t$ [s]', 'Interpreter', 'latex', 'FontSize', fs);
        grid on;
        
        
        
        % (1) Build time vectors & align true vs. estimated controls
        % -----------------------------------------------------------
        % U_estimate has one row per iteration (N_iter × 2),
        % whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
        %
        % Let N_iter = number of rows in U_estimate
         N_iter = size(u_log, 1);
        
        % Build a time vector for each “control step.”  If your sampling time is T,
        % and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
        t_ctrl = (0:length(u_log(1 : N_iter, :))-1)' * T;  
        %
        % Extract the “true” controls that correspond to each iteration:
        %  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
        % So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
        u_true  = u_log(1 : N_iter, :);   % size = [N_iter × 2]
        
        
        % (2) Plot controls in one figure with 2 subplots
        % ------------------------------------------------
        control_fig = figure; clf;
        
        % Subplot 1: linear velocity v
        subplot(2,1,1);
        plot(t_ctrl, u_true(:,1),    'color',  col1,   'LineWidth', lw); hold on;

        % plot(t_ctrl, u_log_nom(:,1),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
        % xlabel('Time [s]');
        % ylabel('v [m/s]');
        ylabel('$v(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        % legend('u\_log ','u\_nom','Location','best');
        % title('Control → linear velocity v');
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        
        % Subplot 2: angular velocity ω
        subplot(2,1,2);
        plot(t_ctrl, u_true(:,2),   'color',  col1,   'LineWidth', lw); hold on;
        % plot(t_ctrl, u_log_nom(:,2),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
        % ylabel('\omega [rad/s]');
        ylabel('$\omega(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t [s]$', 'Interpreter', 'latex', 'FontSize', fs);
        % legend('u\_log (true)','U\_estimate','Location','best');
        % title('Control → angular velocity \omega');
        grid on;


        inputfile='Big_ARG.jpg';
        load('AGR14.mat');
        
        img= imread(inputfile); 
        map=img;
        
        farm_fig = figure;
        imshow(map);
        
        hold on
        x_log(:,1:2) = 10*x_log(:,1:2);
        plot(x_log(:,1), x_log(:,2), 'color',  col1, 'LineWidth', lw)
        % hold on
        % scatter(x_meas(:,1), x_meas(:,2), ...
        % 4, 'filled', ...
        % 'MarkerFaceAlpha',0.8,'MarkerEdgeAlpha',0.8);
        % plot(x_meas(:,1), x_meas(:,2), 'color',  col1, 'LineWidth', lw)
%}


x0 = x_init;
x_nom_log = [];
x_nom_log= [x_nom_log; x0'];    % at t = 0, the nominal = initial state

t0 = 0;

xx(:,1) = x0; % xx contains the history of states
t(1) = t0;

u0 = zeros(N,2);        % two control inputs for each robot
X0 = repmat(x0,1,N+1)'; % initialization of the states decision variables



% Start MPC
mpciter = 0;
x_log = [];
u_log=[];
u_log_nom = [];

x_log = [x_log; x0'];
stage_cost = 0;
total_cost = 0;

% tic
Robust_NMPC = 0;

threshold_1 = 0.6;
threshold_2 = 0.2;
if mode
    threshold_1 = 0.00001;
    threshold_2 = 0.00001;
end
% while(norm(x0(1:2) - xs(1:2), 2) > 1.5 && mpciter < sim_tim / T)
while((norm(x0(1:2) - xs(1:2), 2) > threshold_1  || abs(x0(3) - xs(3)) > threshold_2 ) && mpciter < sim_tim / T)
 % while(norm((x0-xs),2) > 0.5 && mpciter < sim_tim / T)
    
  % while(mpciter < sim_tim / T)
        % x0 = x0 + sqrt(meas_cov)*randn(3,1);
        args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % initial value of the optimization variables
        args_mpc.x0  = [reshape(X0',3*(N+1),1);reshape(u0',2*N,1)];
        sol_mpc = solver_mpc('x0', args_mpc.x0, 'lbx', args_mpc.lbx, 'ubx', args_mpc.ubx,...
            'lbg', args_mpc.lbg, 'ubg', args_mpc.ubg,'p',args_mpc.p);
        u_mpc = reshape(full(sol_mpc.x(3*(N+1)+1:end))',2,N)'; % get controls only from the solution
        % x_log(:,1:3,mpciter+1)= reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        
        % u_log= [u_log ; u_mpc(1,:)];
        t(mpciter+1) = t0;
        
        % Apply the control and shift the solution
        % [t0, x_nom, u0] = shift(T, t0, x0, u_mpc,f_mpc);
        

        if Robust_NMPC
            % x_nom_log(mpciter+2, :) = x_nom';
            % x_nom_log = [x_nom_log; x_nom'];
            u_log_nom = [u_log_nom; u0(1,:)];
            % mu controller
            y = x0+ sqrt(meas_cov)*randn(3,1);
            x_meas = [x_meas; y'];
            e = -(y-x0);
            % e = -(y-xs);
            % controller one‐step
            xC(:,mpciter+2) = Ak*xC(:,mpciter+1) + Bk*e;
            u_mu = Ck*xC(:,mpciter+1) + Dk*e;
            u_mu(1) = min(max(u_mu(1),v_min),v_max);
            u_mu(2) = min(max(u_mu(2),omega_min),omega_max);
            u0(1,:) = u_mu'+u_mpc(1,:)+ (con_cov*randn(2,1))';
            u_log= [u_log ; u0(1,:) ];
            stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u0(1,:)*R_mpc*u0(1,:)';
            total_cost = total_cost + stage_cost;
            [t0, x0, u0] = shift(T, t0, x0, u0,f_mpc);
            
            % u_log2 = [u_log ; u_mu' + u_mpc(1,:)];

        else
            u0(1,:) = u_mpc(1,:)+ (con_cov*randn(2,1))';
            u_log= [u_log ; u0(1,:)]; 
            stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u0(1,:)*R_mpc*u0(1,:)';
            total_cost = total_cost + stage_cost;
            [t0, x0, u0] = shift(T, t0, x0, u0,f_mpc);
            x0 = x0 + sqrt(meas_cov)*randn(3,1);
            x_meas = [x_meas; x0'];
            
        end
        

        
        x_log = [x_log; x0'];
       
        xx(:,mpciter+2) = x0;
        X0 = reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        % Shift trajectory to initialize the next step
        X0 = [X0(2:end,:);X0(end,:)];

        mpciter
        mpciter = mpciter + 1;

  end
% toc

cost = total_cost;

%{
        %% ========================================================================
        %  After the main simulation loop (i.e. right after "toc"), add:
        
        
        %% Build t_state as you already do:
        t_state = (0:size(x_log,1)-1)' * T;
        
        %% Now plot both together:
        figure(states_fig)
        hold on
        % Subplot 1: x‐position
        subplot(3,1,1);
        hold on
        ax1 = plot(t_state, x_log(:,1),  'color',  col2,  'LineWidth', lw); hold on;
        % plot(t_state, x_nom_log(:,1),'r--', 'LineWidth', 1.5);
        % xlabel('Time [s]');
        ylabel('$x(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        legend('Nominal MPC', 'Robust MPC');
        % Subplot 2: y‐position
        subplot(3,1,2);
        hold on
        ax2 = plot(t_state, x_log(:,2),  'color',  col2,  'LineWidth', lw); hold on;
        ylabel('$y(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});
        grid on;
        
        % Subplot 3: theta (heading)
        subplot(3,1,3);
        hold on
        ax3 = plot(t_state, x_log(:,3),  'color',  col2,  'LineWidth', lw); hold on;
        ylabel('$\theta(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t$ [s]', 'Interpreter', 'latex', 'FontSize', fs);
        grid on;
        
        
        
        % (1) Build time vectors & align true vs. estimated controls
        % -----------------------------------------------------------
        % U_estimate has one row per iteration (N_iter × 2),
        % whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
        %
        % Let N_iter = number of rows in U_estimate
         N_iter = size(u_log, 1);
        
        % Build a time vector for each “control step.”  If your sampling time is T,
        % and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
        t_ctrl = (0:length(u_log(1 : N_iter, :))-1)' * T;  
        %
        % Extract the “true” controls that correspond to each iteration:
        %  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
        % So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
        u_true  = u_log(1 : N_iter, :);   % size = [N_iter × 2]
        
        
        % (2) Plot controls in one figure with 2 subplots
        % ------------------------------------------------
        figure(control_fig);
        hold on;
        
        % Subplot 1: linear velocity v
        subplot(2,1,1);
        hold on
        plot(t_ctrl, u_true(:,1),    'color',  col2,   'LineWidth', lw); hold on;
        legend('Nominal MPC', 'Robust MPC');
        % plot(t_ctrl, u_log_nom(:,1),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
        % xlabel('Time [s]');
        % ylabel('v [m/s]');
        ylabel('$v(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        % legend('u\_log ','u\_nom','Location','best');
        % title('Control → linear velocity v');
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        
        % Subplot 2: angular velocity ω
        subplot(2,1,2);
        hold on
        plot(t_ctrl, u_true(:,2),   'color',  col2,   'LineWidth', lw); hold on;
        % plot(t_ctrl, u_log_nom(:,2),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
        % ylabel('\omega [rad/s]');
        ylabel('$\omega(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t [s]$', 'Interpreter', 'latex', 'FontSize', fs);
        % legend('u\_log (true)','U\_estimate','Location','best');
        % title('Control → angular velocity \omega');
        grid on;

        inputfile='Big_ARG.jpg';
        load('AGR14.mat');
        
        img= imread(inputfile); 
        map=img;
        
        % farm_fig = figure;
        figure(farm_fig)
        hold on
        % imshow(map);
        
        hold on
        x_log(:,1:2) = 10*x_log(:,1:2);
        plot(x_log(:,1), x_log(:,2), 'color',  col2, 'LineWidth', 2)
%}



else
%% MPC Setup
x = SX.sym('x'); y = SX.sym('y'); theta = SX.sym('theta');
states = [x;y;theta]; n_states = length(states);

v = SX.sym('v'); omega = SX.sym('omega');
controls = [v;omega]; n_controls = length(controls);
rhs_mpc = [v*cos(theta);v*sin(theta);omega]; % system r.h.s

f_mpc = Function('f',{states,controls},{rhs_mpc}); % nonlinear mapping function f(x,u)
U_mpc = SX.sym('U',n_controls,N); % Decision variables (controls)++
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

args_mpc.lbx(1:3:3*(N+1),1) = -inf; %state x lower bound
args_mpc.ubx(1:3:3*(N+1),1) = inf; %state x upper bound
args_mpc.lbx(2:3:3*(N+1),1) = -inf; %state y lower bound
args_mpc.ubx(2:3:3*(N+1),1) = inf; %state y upper bound
args_mpc.lbx(3:3:3*(N+1),1) = -inf; %state theta lower bound
args_mpc.ubx(3:3:3*(N+1),1) = inf; %state theta upper bound

args_mpc.lbx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_min; %v lower bound
args_mpc.ubx(3*(N+1)+1:2:3*(N+1)+2*N,1) = v_max; %v upper bound
args_mpc.lbx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_min; %omega lower bound
args_mpc.ubx(3*(N+1)+2:2:3*(N+1)+2*N,1) = omega_max; %omega upper bound

%% MHE Setup


rhs_mhe = [v*cos(theta);v*sin(theta);omega]; % system r.h.s
f_mhe = Function('f',{states,controls},{rhs_mhe}); % MOTION MODEL


measurement_rhs = [x; y; theta];
h = Function('h',{states},{measurement_rhs}); % MEASUREMENT MODEL

% Decision variables
U_mhe = SX.sym('U',n_controls,N_MHE);    %(controls)
X_mhe = SX.sym('X',n_states,(N_MHE+1));  %(states) [remember multiple shooting]

% P_mhe = SX.sym('P', 3 , (N_MHE+1));
% total number of scalar “measurements” = 3*(N_MHE+1)  +  2*(N_MHE)
n_par = n_states*(N_MHE+1)  +  n_controls*N_MHE;  
P_mhe = SX.sym('P', n_par , 1);

% parameters (include r and alpha measurements as well as controls measurements)

V = inv(sqrt(meas_cov)); % weighing matrices (output)  y_tilde - y
W = inv(sqrt(con_cov)); % weighing matrices (input)   u_tilde - u

offset_y = 0;                              % y‐block starts at index 1
offset_u = n_states*(N_MHE+1);             % u‐block starts right after all y’s
obj_mhe = 0; % Objective function
g_mhe = [];  % constraints vector
for k = 1:(N_MHE+1)
    % 1) extract the k–th state measurement y_tilde(k‐1):
    y_tilde_k = P_mhe(offset_y + (k-1)*n_states + (1:n_states));  
    %           ^ this is a 3×1 vector = done in pure MATLAB indexing
    
    st_mhe = X_mhe(:,k); 
    h_x   = h(st_mhe);                          % predicted output
    
    obj_mhe = obj_mhe + (y_tilde_k - h_x)' * V * (y_tilde_k - h_x);
end

for k = 1:N_MHE
    % 2) extract the k–th input measurement u_tilde(k-1):
    u_tilde_k = P_mhe( offset_u + (k-1)*n_controls + (1:n_controls) );
    
    con = U_mhe(:,k);
    obj_mhe = obj_mhe + (u_tilde_k - con)' * W * (u_tilde_k - con);
end


% for k = 1:N_MHE+1
%     st_mhe = X_mhe(:,k);
%     h_x = h(st_mhe);
%     y_tilde = P_mhe(:,k);
%     obj_mhe = obj_mhe+ (y_tilde-h_x)' * V * (y_tilde-h_x); % calculate obj
% end

% for k = 1:N_MHE
%     con = U_mhe(:,k);
%     u_tilde = P_mhe(:,N_MHE+ k);
%     obj_mhe = obj_mhe+ (u_tilde-con)' * W * (u_tilde-con); % calculate obj
% end

% multiple shooting constraints
for k = 1:N_MHE
    st_mhe = X_mhe(:,k);  con = U_mhe(:,k);
    st_next = X_mhe(:,k+1);
    f_value = f_mhe(st_mhe,con);
    st_next_euler = st_mhe+ (T*f_value);
    g_mhe = [g_mhe;st_next-st_next_euler]; % compute constraints
end

% make the decision variable one column  vector
OPT_variables_mhe = [reshape(X_mhe,3*(N_MHE+1),1) ;reshape(U_mhe,2*N_MHE,1)];

nlp_mhe = struct('f', obj_mhe, 'x', OPT_variables_mhe, 'g', g_mhe, 'p', P_mhe);

opts_mhe = struct;
opts_mhe.ipopt.max_iter = 2000;
opts_mhe.ipopt.print_level =0;%0,3
opts_mhe.print_time = 0;
opts_mhe.ipopt.acceptable_tol =1e-8;
opts_mhe.ipopt.acceptable_obj_change_tol = 1e-6;

solver_mhe = nlpsol('solver', 'ipopt', nlp_mhe,opts_mhe);


args_mhe = struct;

args_mhe.lbg(1:n_states*(N_MHE)) = 0;
args_mhe.ubg(1:n_states*(N_MHE)) = 0;

args_mhe.lbx(1:n_states:n_states*(N_MHE+1),1) = -inf; %state x lower bound
args_mhe.ubx(1:n_states:n_states*(N_MHE+1),1) = inf; %state x upper bound
args_mhe.lbx(2:n_states:n_states*(N_MHE+1),1) = -inf; %state y lower bound
args_mhe.ubx(2:n_states:n_states*(N_MHE+1),1) = inf; %state y upper bound
args_mhe.lbx(3:n_states:n_states*(N_MHE+1),1) = -inf; %state theta lower bound
args_mhe.ubx(3:n_states:n_states*(N_MHE+1),1) = inf; %state theta upper bound

args_mhe.lbx(n_states*(N_MHE+1)+1:2:n_states*(N_MHE+1)+2*N_MHE,1) = v_min; %v lower bound
args_mhe.ubx(n_states*(N_MHE+1)+1:2:n_states*(N_MHE+1)+2*N_MHE,1) = v_max; %v upper bound
args_mhe.lbx(n_states*(N_MHE+1)+2:2:n_states*(N_MHE+1)+2*N_MHE,1) = omega_min; %omega lower bound
args_mhe.ubx(n_states*(N_MHE+1)+2:2:n_states*(N_MHE+1)+2*N_MHE,1) = omega_max; %omega upper bound

% MHE Simulation loop starts here
%------------------------------------------

t0 = 0;

X_estimate = []; % X_estimate contains the MHE estimate of the states
X_estimate = [X_estimate; x0']; % X_estimate contains the MHE estimate of the states

U_estimate = []; % U_estimate contains the MHE estimate of the controls

U0_mhe = zeros(N_MHE,2);   % two control inputs for each robot
X0_mhe = zeros(N_MHE+1,3); % initialization of the states decision variables
X0_mhe = [x0';x0'];
t0 = 0;

xx(:,1) = x0; % xx contains the history of states
t(1) = t0;

u0 = zeros(N,2);        % two control inputs for each robot
X0 = repmat(x0,1,N+1)'; % initialization of the states decision variables



% Start MPC
mpciter = 0;
x_log = [];
u_log=[];
reached =0;
x_log = [x_log; x0'];
stage_cost = 0;
total_cost = 0;
% the main simulaton loop... it works as long as the error is greater
% than 10^-6 and the number of mpc steps is less than its maximum
% value.
tic
while(norm((x0-xs),2) > 0.05 && mpciter < sim_tim / T)
% while(mpciter < sim_tim / T)
    if mpciter<N_MHE_max
  
        args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % initial value of the optimization variables
        args_mpc.x0  = [reshape(X0',3*(N+1),1);reshape(u0',2*N,1)];
        sol_mpc = solver_mpc('x0', args_mpc.x0, 'lbx', args_mpc.lbx, 'ubx', args_mpc.ubx,...
            'lbg', args_mpc.lbg, 'ubg', args_mpc.ubg,'p',args_mpc.p);
        u_mpc = reshape(full(sol_mpc.x(3*(N+1)+1:end))',2,N)'; % get controls only from the solution
        % x_log(:,1:3,mpciter+1)= reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY

        if(norm((x0-xs),2) < 0.05 || reached==1)
            reached =1;
            u_mpc(1,:) = [0 0];
        end
        u_log= [u_log ; u_mpc(1,:)];
        t(mpciter+1) = t0;
        % Apply the control and shift the solution
        [t0, x0, u0] = shift(T, t0, x0, u_mpc,f_mpc);
        x0 = x0 + sqrt(meas_cov)*randn(3,1);
        x_log = [x_log; x0'];
        xx(:,mpciter+2) = x0;
        X0 = reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        % Shift trajectory to initialize the next step
        X0 = [X0(2:end,:);X0(end,:)];
        mpciter
        mpciter = mpciter + 1;



        N_MHE = mpciter;
        mheiter = mpciter
        % Decision variables
        U_mhe = SX.sym('U',n_controls,N_MHE);    %(controls)
        X_mhe = SX.sym('X',n_states,(N_MHE+1));  %(states) [remember multiple shooting]
        % P_mhe = SX.sym('P', 3 , (N_MHE+1));
        % total number of scalar “measurements” = 3*(N_MHE+1)  +  2*(N_MHE)
        n_par = n_states*(N_MHE+1)  +  n_controls*N_MHE;  
        P_mhe = SX.sym('P', n_par , 1);
        
        % parameters (include r and alpha measurements as well as controls measurements)
        
        V = inv(sqrt(meas_cov)); % weighing matrices (output)  y_tilde - y
        W = inv(sqrt(con_cov)); % weighing matrices (input)   u_tilde - u
        
        offset_y = 0;                              % y‐block starts at index 1
        offset_u = n_states*(N_MHE+1);             % u‐block starts right after all y’s
        obj_mhe = 0; % Objective function
        g_mhe = [];  % constraints vector
        for k = 1:(N_MHE+1)
            % 1) extract the k–th state measurement y_tilde(k‐1):
            y_tilde_k = P_mhe(offset_y + (k-1)*n_states + (1:n_states));  
            %           ^ this is a 3×1 vector = done in pure MATLAB indexing
            
            st_mhe = X_mhe(:,k); 
            h_x   = h(st_mhe);                          % predicted output
            
            obj_mhe = obj_mhe + (y_tilde_k - h_x)' * V * (y_tilde_k - h_x);
        end

        for k = 1:N_MHE
            % 2) extract the k–th input measurement u_tilde(k-1):
            u_tilde_k = P_mhe( offset_u + (k-1)*n_controls + (1:n_controls) );
            
            con = U_mhe(:,k);
            obj_mhe = obj_mhe + (u_tilde_k - con)' * W * (u_tilde_k - con);
        end

        
        % for k = 1:N_MHE+1
        %     st_mhe = X_mhe(:,k);
        %     h_x = h(st_mhe);
        %     y_tilde = P_mhe(:,k);
        %     obj_mhe = obj_mhe+ (y_tilde-h_x)' * V * (y_tilde-h_x); % calculate obj
        % end
        
        % for k = 1:N_MHE
        %     con = U_mhe(:,k);
        %     u_tilde = P_mhe(:,N_MHE+ k);
        %     obj_mhe = obj_mhe+ (u_tilde-con)' * W * (u_tilde-con); % calculate obj
        % end
        
        % multiple shooting constraints
        for k = 1:N_MHE
            st_mhe = X_mhe(:,k);  con = U_mhe(:,k);
            st_next = X_mhe(:,k+1);
            f_value = f_mhe(st_mhe,con);
            st_next_euler = st_mhe+ (T*f_value);
            g_mhe = [g_mhe;st_next-st_next_euler]; % compute constraints
        end
        
        % make the decision variable one column  vector
        OPT_variables_mhe = [reshape(X_mhe,3*(N_MHE+1),1) ;reshape(U_mhe,2*N_MHE,1)];
        
        nlp_mhe = struct('f', obj_mhe, 'x', OPT_variables_mhe, 'g', g_mhe, 'p', P_mhe);
        
        opts_mhe = struct;
        opts_mhe.ipopt.max_iter = 2000;
        opts_mhe.ipopt.print_level =0;%0,3
        opts_mhe.print_time = 0;
        opts_mhe.ipopt.acceptable_tol =1e-8;
        opts_mhe.ipopt.acceptable_obj_change_tol = 1e-6;
        
        solver_mhe = nlpsol('solver', 'ipopt', nlp_mhe,opts_mhe);
        
        
        args_mhe = struct;
        
        args_mhe.lbg(1:n_states*(N_MHE)) = 0;
        args_mhe.ubg(1:n_states*(N_MHE)) = 0;
        
        args_mhe.lbx(1:n_states:n_states*(N_MHE+1),1) = -inf; %state x lower bound
        args_mhe.ubx(1:n_states:n_states*(N_MHE+1),1) = inf; %state x upper bound
        args_mhe.lbx(2:n_states:n_states*(N_MHE+1),1) = -inf; %state y lower bound
        args_mhe.ubx(2:n_states:n_states*(N_MHE+1),1) = inf; %state y upper bound
        args_mhe.lbx(3:n_states:n_states*(N_MHE+1),1) = -inf; %state theta lower bound
        args_mhe.ubx(3:n_states:n_states*(N_MHE+1),1) = inf; %state theta upper bound
        
        args_mhe.lbx(n_states*(N_MHE+1)+1:2:n_states*(N_MHE+1)+2*N_MHE,1) = v_min; %v lower bound
        args_mhe.ubx(n_states*(N_MHE+1)+1:2:n_states*(N_MHE+1)+2*N_MHE,1) = v_max; %v upper bound
        args_mhe.lbx(n_states*(N_MHE+1)+2:2:n_states*(N_MHE+1)+2*N_MHE,1) = omega_min; %omega lower bound
        args_mhe.ubx(n_states*(N_MHE+1)+2:2:n_states*(N_MHE+1)+2*N_MHE,1) = omega_max; %omega upper bound

        
        k = 1;%mpciter+1;
        % args.p   = [y_measurements(k:k+N_MHE,:)',u_log(k:k+N_MHE-1,:)'];
        args_mhe.p = [reshape(x_log(k:k+N_MHE,:)',[],1); reshape(u_log(k:k+N_MHE-1,:)',[],1)];
        % initial value of the optimization variables
        args_mhe.x0  = [reshape(x_log',3*(N_MHE+1),1);reshape(u_log',2*N_MHE,1)];
        sol_mhe = solver_mhe('x0', args_mhe.x0, 'lbx', args_mhe.lbx, 'ubx', args_mhe.ubx,...
        'lbg', args_mhe.lbg, 'ubg', args_mhe.ubg,'p',args_mhe.p);
        U_sol = reshape(full(sol_mhe.x(3*(N_MHE+1)+1:end))',2,N_MHE)'; % get controls only from the solution
        X_sol = reshape(full(sol_mhe.x(1:3*(N_MHE+1)))',3,N_MHE+1)'; % get solution TRAJECTORY
        X_estimate = [X_estimate;X_sol(N_MHE+1,:)];
        U_estimate = [U_estimate;U_sol(N_MHE,:)];
    
        % Shift trajectory to initialize the next step
        X0_mhe = [X_sol(2:end,:);X_sol(end,:)];
        U0_mhe = [U_sol(2:end,:);U_sol(end,:)];
        
        x0 = X_sol(N_MHE+1,:)';
        stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u_mpc(1,:)*R_mpc*u_mpc(1,:)';
        total_cost = total_cost + stage_cost;

    
    else
        
        

        args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % args_mpc.p   = [x0;xs]; % set the values of the parameters vector
        % initial value of the optimization variables
        args_mpc.x0  = [reshape(X0',3*(N+1),1);reshape(u0',2*N,1)];
        sol_mpc = solver_mpc('x0', args_mpc.x0, 'lbx', args_mpc.lbx, 'ubx', args_mpc.ubx,...
            'lbg', args_mpc.lbg, 'ubg', args_mpc.ubg,'p',args_mpc.p);
        u_mpc = reshape(full(sol_mpc.x(3*(N+1)+1:end))',2,N)'; % get controls only from the solution
        % x_log(:,1:3,mpciter+1)= reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        if(norm((x0-xs),2) < 0.05 || reached==1)
            reached =1;
            u_mpc(1,:) = [0 0];
        end
        u_log= [u_log ; u_mpc(1,:)];
        t(mpciter+1) = t0;
        % Apply the control and shift the solution
        [t0, x0, u0] = shift(T, t0, x0, u_mpc,f_mpc);
        x0 = x0  + sqrt(meas_cov)*randn(3,1);
        x_log = [x_log; x0'];
        xx(:,mpciter+2) = x0;
        X0 = reshape(full(sol_mpc.x(1:3*(N+1)))',3,N+1)'; % get solution TRAJECTORY
        % Shift trajectory to initialize the next step
        X0 = [X0(2:end,:);X0(end,:)];
        mpciter
        mpciter = mpciter + 1;


        args_mhe.p = [reshape(x_log(end-N_MHE:end,:)',[],1); reshape(u_log(end-N_MHE+1:end, :)',[],1)];
        % initial value of the optimization variables
        args_mhe.x0  = [reshape(x_log(end-N_MHE:end,:)',3*(N_MHE+1),1);reshape(u_log(end-N_MHE+1:end, :)',2*N_MHE,1)];
        sol_mhe = solver_mhe('x0', args_mhe.x0, 'lbx', args_mhe.lbx, 'ubx', args_mhe.ubx,...
        'lbg', args_mhe.lbg, 'ubg', args_mhe.ubg,'p',args_mhe.p);
        U_sol = reshape(full(sol_mhe.x(3*(N_MHE+1)+1:end))',2,N_MHE)'; % get controls only from the solution
        X_sol = reshape(full(sol_mhe.x(1:3*(N_MHE+1)))',3,N_MHE+1)'; % get solution TRAJECTORY
        X_estimate = [X_estimate;X_sol(N_MHE+1,:)];
        U_estimate = [U_estimate;U_sol(N_MHE,:)];
    
        % Shift trajectory to initialize the next step
        X0_mhe = [X_sol(2:end,:);X_sol(end,:)];
        U0_mhe = [U_sol(2:end,:);U_sol(end,:)];
        
        x0 = X_sol(N_MHE+1,:)';
        stage_cost = (x0-xs)'*Q_mpc*(x0-xs) + u_mpc(1,:)*R_mpc*u_mpc(1,:)';
        total_cost = total_cost + stage_cost;

    end
    
end
toc
cost = total_cost;


%% ========================================================================
%  After the main simulation loop (i.e. right after "toc"), add:

% (1) Build time vectors & align true vs. estimated controls
% -----------------------------------------------------------
% U_estimate has one row per iteration (N_iter × 2),
% whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
%
% Let N_iter = number of rows in U_estimate
N_iter = size(U_estimate, 1);

% Build a time vector for each “control step.”  If your sampling time is T,
% and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
t_ctrl = (0:length(u_log(1 : N_iter, :))-1)' * T;  
%
% Extract the “true” controls that correspond to each iteration:
%  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
% So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
u_true  = u_log(1 : N_iter, :);   % size = [N_iter × 2]
u_est   = U_estimate;               % size = [N_iter × 2]


% (2) Plot controls in one figure with 2 subplots
% ------------------------------------------------
figure(1); clf;

% Subplot 1: linear velocity v
subplot(2,1,1);
plot(t_ctrl, u_true(:,1),    'b-',   'LineWidth', 1.2); hold on;
plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('v [m/s]');
legend('u\_log','U\_estimate','Location','best');
title('Control → linear velocity v');
grid on;

% Subplot 2: angular velocity ω
subplot(2,1,2);
plot(t_ctrl, u_true(:,2),    'b-',   'LineWidth', 1.2); hold on;
plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\omega [rad/s]');
% legend('u\_log (true)','U\_estimate','Location','best');
title('Control → angular velocity \omega');
grid on;


% (3) Build time vectors & align true vs. estimated states
% ---------------------------------------------------------
% X_estimate has one row per iteration (N_iter × 3).  x_log has one extra
% initial row (actually x_log(1,:) == x_log(2,:) == initial state).  So
% the “true” state at iteration i is stored in x_log(i+1,:).
%
% Build t_state = (1:N_iter)*T
t_state = (0:length(x_log(1 : N_iter, :)))' * T;

% Extract the “true” state rows from x_log:
x_true = x_log;    % size = [N_iter × 3]
x_est  = X_estimate;                % size = [N_iter × 3]


% (4) Plot states in a second figure with 3 subplots
% ----------------------------------------------------
figure(2); clf;

% Subplot 1: x‐position
subplot(3,1,1);
plot(t_state, x_true(:,1),    'b-',   'LineWidth', 1.2); hold on;
plot(t_state, x_est(:,1),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('x [m]');
legend('x\_log ','X\_estimate','Location','best');
title('State → x position');
grid on;

% Subplot 2: y‐position
subplot(3,1,2);
plot(t_state, x_true(:,2),    'b-',   'LineWidth', 1.2); hold on;
plot(t_state, x_est(:,2),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('y [m]');
legend('x\_log (true)','X\_estimate','Location','best');
title('State → y position');
grid on;

% Subplot 3: theta (heading)
subplot(3,1,3);
plot(t_state, x_true(:,3),    'b-',   'LineWidth', 1.2); hold on;
plot(t_state, x_est(:,3),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\theta [rad]');
% legend('x\_log (true)','X\_estimate','Location','best');
title('State → heading \theta');
grid on;

%}
end


end