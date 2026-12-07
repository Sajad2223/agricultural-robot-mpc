clear; clc;
close all; 
rng(1);
import casadi.*

%% Setup
global Ts_MPC Ts_mu N simTime Tsim ...
       Q R v_min v_max w_min w_max ...
       goal Kmu_d A_c B_c C_c D_c
Ts_MPC = 0.2;             % outer sampling [s]
Ts_mu  = 0.2;            % inner sampling [s]  (µ‑controller)
N      = 10;              % prediction horizon → 2 s
simTime= 25;              % total time [s]
Tsim   = simTime / Ts_MPC;

Q = diag([1 1 0.1]);
R = diag([0.1 0.01]);

v_min = 0;  v_max = 10;
w_min = -pi; w_max = pi;

goal  = [0; 0; 0];        % single final waypoint
x0plant = [5, 0, 0];  
sim_time = 30;
t_d       = 0:0.01:sim_time;  
Ts_mu =0.02;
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


%% System model 2
% ------------ build CasADi models -----------------------------------
    x  = SX.sym('x',3);  u = SX.sym('u',2);
    x_next_MPC  = [ x(1)+Ts_MPC*u(1)*cos(x(3));
                    x(2)+Ts_MPC*u(1)*sin(x(3));
                    x(3)+Ts_MPC*u(2) ];
    f_MPC  = Function('f_MPC',{x,u},{x_next_MPC});

    x_next_mu   = [ x(1)+Ts_mu *u(1)*cos(x(3));
                    x(2)+Ts_mu *u(1)*sin(x(3));
                    x(3)+Ts_mu *u(2) ];
    
    X = SX.sym('X',3,N+1);  U = SX.sym('U',2,N);
    P = SX.sym('P',3+3*(N+1));     % [x0 ; ref_path(:)]

    obj = (X(:,N+1)-P(end-2:end))'*Q*(X(:,N+1)-P(end-2:end));
    g   = [ X(:,1)-P(1:3) ];

    for k = 1:N
        ref_k = P(3*k+1:3*k+3);
        obj = obj + (X(:,k)-ref_k)'*Q*(X(:,k)-ref_k) + U(:,k)'*R*U(:,k);
        g   = [ g ; X(:,k+1)-f_MPC(X(:,k),U(:,k)) ];
    end

    nlp = struct('f',obj,'x',[X(:);U(:)],'g',g,'p',P);
    opts.ipopt.print_level = 0; opts.print_time = 0;
    solver = nlpsol('solver','ipopt',nlp,opts);

    nX_MPC = 3*(N+1);  nU_MPC = 2*N;
    lbx = -inf(nX_MPC+nU_MPC,1); ubx =  inf(nX_MPC+nU_MPC,1);
    for k = 1:N                       % input bounds
        lbx(nX_MPC+2*k-1) = v_min; ubx(nX_MPC+2*k-1) = v_max;
        lbx(nX_MPC+2*k  ) = w_min; ubx(nX_MPC+2*k  ) = w_max;
    end
    lbg = zeros(3*(N+1),1);  ubg = lbg;



%%
% preallocate
Nsamp = 1;
Ninner = round(Ts_MPC/Ts_mu);
nX  = size(c2d(usample(G_unc,1),Ts_mu,'zoh').A,1);   % plant states
nXC = size(Ak,1);                                  % controller states
x_all  = zeros(nX,  numel(t_d), Nsamp);
y_all  = zeros(3,   numel(t_d), Nsamp);
U_all  = zeros(2, numel(t_d), Nsamp);    % control inputs [v; ω]

for k = 1:Nsamp


  % 1) sample & discretize plant
  Gk   = usample(G_unc,1);
  Gk_d = c2d(Gk, Ts_mu, 'zoh');
  Ad = Gk_d.A;  Bd = Gk_d.B;  Cd = Gk_d.C(1:3,:);  Dd = Gk_d.D(1:3,:);

  % 2) init states
  x_mu  = zeros(nX,  numel(t_d));
  xC = zeros(nXC, numel(t_d));
  x_mu(1:3,1) = x0plant;   

  % 3) simulate
  for i = 1:numel(t_d)-1

    ref_path = repmat(goal,1,N+1);   
    Pval = [x_mu(:,i) ; ref_path(:)];
    
    % warm start
    init = zeros(nX_MPC+nU_MPC,1);
    
    sol  = solver('x0',init,'lbx',lbx,'ubx',ubx,...
                  'lbg',lbg,'ubg',ubg,'p',Pval);
    sol  = full(sol.x);
    Xsol = reshape(sol(1:nX_MPC),3,[]);
    Usol = reshape(sol(nX_MPC+1:end),2,[]);
    
    x_nom = Xsol(:,1);      u_nom = Usol(:,1);
    x_nom = robot_model(x_nom, u_nom, Ts_MPC);

    
    for j=1:Ninner
        % measurement = error states (reference=0)
        y = Cd*x_mu(:,i);
        % x_nom = [0;0;0];
        e = (y-x_nom);
        
        % controller one‐step
        xC(:,i+1) = Ak*xC(:,i) + Bk*e;
        u         = Ck*xC(:,i) + Dk*e;
    
        % plant one‐step
        % x_mu(:,i+1)  = Ad*x_mu(:,i) + Bd*u;
        x_mu(:,i+1) = robot_model(x_mu(:,i), u_nom, Ts_MPC);
        U_all(:, i, k) = u;

    end
  end

  % store
  x_all(:,:,k) = x_mu;
  y_all(:,:,k) = Cd*x_mu;   % or collect inside loop
end

%% --- Plotting
figure;
stateLbl = {'e_x (m)', 'e_y (m)', 'e_\theta (rad)'};
for s = 1:3
  subplot(3,1,s);
  hold on; grid on;
  for k = 1:Nsamp
    plot(t_d, y_all(s,:,k), 'LineWidth', 1.2);
  end
  ylabel(stateLbl{s});
  if s==1, title('Pose‐error convergence (discrete, manual loop)'); end
  if s==3, xlabel('Time (s)'); end
end

%% Control inputs
figure;

% Linear velocity v
subplot(2,1,1);
hold on; grid on;
plot(t_d, squeeze(U_all(1,:,:)), 'LineWidth', 1.2);
ylabel('v (m/s)');
title('Linear velocity command');
xlim([t_d(1), t_d(end)]);

% Angular velocity ω
subplot(2,1,2);
hold on; grid on;
plot(t_d, squeeze(U_all(2,:,:)), 'LineWidth', 1.2);
ylabel('ω (rad/s)');
xlabel('Time (s)');
title('Angular velocity command');
xlim([t_d(1), t_d(end)]);




%% Functions
function x_next = robot_model(x, u, dt)
% robot_dynamics_nonlinear - Computes the next state of a nonholonomic robot
%
% Syntax: x_next = robot_dynamics_nonlinear(x, u, dt)
%
% Inputs:
%   x  - Current state [x; y; theta] (3x1 vector)
%   u  - Control input [v; omega] (2x1 vector)
%   dt - Time step (scalar)
%
% Outputs:
%   x_next - Next state [x_next; y_next; theta_next] (3x1 vector)

% Extract current state
x_pos   = x(1);
y_pos   = x(2);
theta   = x(3);

% Extract control inputs
v       = u(1);  % linear velocity
omega   = u(2);  % angular velocity

% Nonlinear motion model (unicycle)
x_next = zeros(3,1);
x_next(1) = x_pos   + dt * v * cos(theta);
x_next(2) = y_pos   + dt * v * sin(theta);
x_next(3) = theta   + dt * omega;

end