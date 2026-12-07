clc
clear all
close all


x0 = [0 ; 0 ; 0];    % initial condition.
xs = [5 ; 0 ; 0]; % Reference posture.
robot_number = 2;

[cost_1, x_log_1,u_log_1] = MPC_mu_cost(x0, xs, robot_number);

% x0 = [5 ; 0 ; 0];    % initial condition.
xs = [5 ; 0 ; pi/2]; % Reference posture.
[cost_2, x_log_2 ,u_log_2] = MPC_mu_cost(x_log_1(end,:)', xs, robot_number);

%% ========================================================================
%  After the main simulation loop (i.e. right after "toc"), add:

x_log = [x_log_1;x_log_2];
u_log = [u_log_1;u_log_2];
%% Build t_state as you already do:
T = 0.2;
t_state = (0:size(x_log,1)-1)' * T;

%% Now plot both together:
figure; clf;

% Subplot 1: x‐position
subplot(3,1,1);
plot(t_state, x_log(:,1),    'b-',  'LineWidth', 1.2); hold on;
% plot(t_state, x_nom_log(:,1),'r--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('x [m]');
% legend('True (x\_log)','Nominal (x\_nom)','Location','best');
title('State → x position');
grid on;

% Subplot 2: y‐position
subplot(3,1,2);
plot(t_state, x_log(:,2),    'b-',  'LineWidth', 1.2); hold on;
% plot(t_state, x_nom_log(:,2),'r--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('y [m]');
% legend('True','Nominal','Location','best');
title('State → y position');
grid on;

% Subplot 3: theta (heading)
subplot(3,1,3);
plot(t_state, x_log(:,3),    'b-',  'LineWidth', 1.2); hold on;
% plot(t_state, x_nom_log(:,3),'r--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\theta [rad]');
% legend('True','Nominal','Location','best');
title('State → heading \theta');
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
figure; clf;

% Subplot 1: linear velocity v
subplot(2,1,1);
plot(t_ctrl, u_true(:,1),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_log_nom(:,1),    'r--',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('v [m/s]');
legend('u\_log ','u\_nom','Location','best');
title('Control → linear velocity v');
grid on;

% Subplot 2: angular velocity ω
subplot(2,1,2);
plot(t_ctrl, u_true(:,2),    'b-',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_log_nom(:,2),    'r--',   'LineWidth', 1.2); hold on;
% plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('\omega [rad/s]');
% legend('u\_log (true)','U\_estimate','Location','best');
title('Control → angular velocity \omega');
grid on;