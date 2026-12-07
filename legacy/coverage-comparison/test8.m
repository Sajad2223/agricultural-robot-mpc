clear; clc; close all;
import casadi.*

v0_nom     = 1;   
theta0_nom = pi; 

dv     = ureal('dv',0,'Range',[-1  1]); 
dtheta = ureal('dtheta',0,'Range',[-1   1]);

% nominnal value + uncertain vlue
v0     = v0_nom + dv;
theta0 = theta0_nom + dtheta;

s0 = sin(theta0_nom);
c0 = cos(theta0_nom);

% A_unc = [ 0, 0,  -v0_nom*s0*(1+dv)-v0_nom*c0*dtheta;
%           0, 0,   v0_nom*c0*(1+dv)-v0_nom*s0*dtheta;
%           0, 0,    0                        ];

% A_unc = [ 0, 0, -v0*sin(theta0_nom );
%           0, 0,  v0*cos(theta0_nom );
%           0, 0,            0 ];

A_unc = [ 0, 0, -v0*(sin(theta0_nom)+cos(theta0_nom)*dtheta);
          0, 0,  v0*(cos(theta0_nom)-sin(theta0_nom)*dtheta);
          0, 0,            0 ];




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

% Performance / control‑effort weights 
s        = tf('s');
Wp_siso = makeweight(150, 0.5, 0.01);  % If tracking is too slow -> Increase low-frequency gain
Wu_siso = makeweight(0.1, 10, 20);   % If controller is too aggressive  -> Increase high-frequency gain

Wp = blkdiag(Wp_siso, Wp_siso, Wp_siso); 
Wu = blkdiag(Wu_siso, Wu_siso);   


% Augmented plant: inputs = [w ; u], outputs = [z ; y]
P_aug = augw(G_unc, Wp, Wu, []); 

% (D–K iteration)
nmeas = 3;     % measured outputs  y = [x;y;theta]
nctrl = 2;     % control inputs    u = [v;w]

fprintf('\nRunning musyn ...\n');
[Kmu,muBound,DKinfo] = musyn(P_aug,nmeas,nctrl);
fprintf('   Best μ upper‑bound: %.3f\n',muBound);
isstable(Kmu)

%Robustness checks
CL_unc = lft(P_aug,Kmu);  % closed loop with uncertainty
isstable(CL_unc)
[stabmarg, destabunc, report] = robstab(CL_unc)

[stabMargin,~]  = robuststab(CL_unc);
[perfMargin,~]  = robustperf(CL_unc);
wcg             = wcgain(CL_unc);

fprintf('   Robust‑stability margin  : %.3f\n', stabMargin.LowerBound);
fprintf('   Robust‑performance margin: %.3f\n', perfMargin.LowerBound);
% fprintf('   Worst‑case H inf norm       : %.3f\n', wcg);

%% Time‑domain test on random uncertainty samples
Nsamp   = 1;
P_samp  = usample(P_aug,Nsamp);  

x0plant = [5, 0, 0];       
t       = 0:0.2:30;  
stateLbl = {'x  (m)', 'y  (m)', '\theta  (rad)'};

figure;

% for s = 1:3                  
%     subplot(3,1,s); hold on; grid on;
%     for k = 1:Nsamp
%         CLk = lft(P_samp(:,:,k),Kmu);
%         x0  = zeros(size(CLk.A,1),1);
%         x0(1:3) = x0plant;
% 
%         [y_sim,tout] = initial(CLk,x0,t);       
%         plot(tout, y_sim(:,s));  
%     end
%     ylabel(stateLbl{s});
%     if s == 1, title('Pose‑error convergence (random uncertainty samples)'); end
%     if s == 3, xlabel('Time (s)'); end
% end



%%
Ts     = 0.2;                  % sampling period
t_d    = 0:Ts:50;              % discrete‐time vector
Nsamp  = 1;
P_samp = usample(P_aug, Nsamp); % P_aug is the discrete‐time augmented plant
x0plant = [5; 0; 0];

figure; 
stateLbl = {'x  (m)', 'y  (m)', '\theta  (rad)'};



Kd = c2d(Kmu, Ts, 'zoh');
[Ak, Bk, Ck, Dk, Tk] = ssdata(Kd);   % Tk is the sampling time, should equal Ts




%% --- assume you’ve already done: 
%   Ts = 0.02;
%   Kd = c2d(Kmu, Ts, 'zoh');
%   [Ak, Bk, Ck, Dk, ~] = ssdata(Kd);
%   G_unc, x0plant, t_d, Nsamp defined as before

% preallocate
nX  = size(c2d(usample(G_unc,1),Ts,'zoh').A,1);   % plant states
nXC = size(Ak,1);                                  % controller states
x_all  = zeros(nX,  numel(t_d), Nsamp);
y_all  = zeros(3,   numel(t_d), Nsamp);
u_all = zeros(2, numel(t_d), Nsamp);  % for control inputs: [v; w]

con_cov = diag([0.05 deg2rad(2)]).^2;
meas_cov = diag([0.05 0.05 deg2rad(2)]).^2;

%% 
x = SX.sym('x'); y = SX.sym('y'); theta = SX.sym('theta');
states = [x;y;theta]; n_states = length(states);

v = SX.sym('v'); omega = SX.sym('omega');
controls = [v;omega]; n_controls = length(controls);
rhs = [v*cos(theta);v*sin(theta);omega]; % system r.h.s

f = Function('f',{states,controls},{rhs}); % nonlinear mapping function f(x,u)

Nsamp = 100;
x0plant = [0; 0; 0];
t0 = 0;
for k = 1:Nsamp
  % 1) sample & discretize plant
  Gk   = usample(G_unc,1);
  Gk_d = c2d(Gk, Ts, 'zoh');
  Ad = Gk_d.A;  Bd = Gk_d.B;  Cd = Gk_d.C(1:3,:);  Dd = Gk_d.D(1:3,:);

  % 2) init states
  x  = zeros(nX,  numel(t_d));
  xC = zeros(nXC, numel(t_d));
  x(1:3,1) = x0plant;   

  % 3) simulate
  for i = 1:numel(t_d)-1
    % measurement = error states (reference=0)
    y = Cd*x(:,i);% +  sqrt(meas_cov)*randn(3,1);
    e = -(y - [5; 0; 0]);

    % controller one‐step
    xC(:,i+1) = Ak*xC(:,i) + Bk*e;
    u         = Ck*xC(:,i) + Dk*e;
    u = u ;%+ sqrt(con_cov)*randn(2,1);
    u = saturate(u, 0.5, pi/4);
    u_all(:,i,k) = u;  % <--- store control input
    % plant one‐step
    x(:,i+1)  = Ad*x(:,i) + Bd*u + sqrt(meas_cov)*randn(3,1);
    % [t0, x(:,i+1), u0] = shift(Ts, t0, x(:,i), u,f);

  end

  % store
  x_all(:,:,k) = x;
  y_all(:,:,k) = Cd*x;   % or collect inside loop
end

%% --- Plotting
figure;
stateLbl = {'x (m)', 'y (m)', '\theta (rad)'};
for s = 1:3
  subplot(3,1,s);
  hold on; grid on;
  for k = 1:Nsamp
    plot(t_d, y_all(s,:,k), 'LineWidth', 1.2);
  end
  ylabel(stateLbl{s});
  if s==1, title('States convergence (discrete, manual loop)'); end
  if s==3, xlabel('Time (s)'); end
end

% Plot control inputs
figure;
uLbl = {'v (m/s)', '\omega (rad/s)'};
for s = 1:2
  subplot(2,1,s);
  hold on; grid on;
  for k = 1:Nsamp
    plot(t_d(1:end-1), squeeze(u_all(s,1:end-1,k)), 'LineWidth', 1.2);
  end
  ylabel(uLbl{s});
  if s == 1, title('Control Inputs'); end
  if s == 2, xlabel('Time (s)'); end
end


function u = saturate(u, v_max, omega_max)
     u(1) = min(max(u(1),-v_max),v_max);
     u(2) = min(max(u(2),-omega_max),omega_max);
end



Gk   = usample(G_unc,1);  
Gk_d = c2d(Gk, Ts, 'zoh');
[Ad, Bd, Cd, Dd] = ssdata(Gk_d);

% allocate once, before the loop:
nX  = size(Ad,1);      % plant states
nXC = size(Ak,1);      % controller states
x  = zeros(nX,  numel(t_d));
xC = zeros(nXC, numel(t_d));
x(1:3,1)  = x0plant;   % your pose-error init
xC(:,1)   = 0;         % assume zero initial controller state

for i = 1:numel(t_d)-1
  %--- measurement (y = error states) ---
  y = Cd * x(:,i) + Dd * [0;0];          % if plant has no direct-feedthrough on w,u to y
  e = y;                                 % since reference = 0

  %--- controller update: xC[k+1] = A_k xC[k] + B_k e[k]
  xC(:,i+1) = Ak * xC(:,i) + Bk * e;

  %--- controller output: u[k] = C_k xC[k] + D_k e[k]
  u = Ck * xC(:,i) + Dk * e;

  %--- plant update: x[k+1] = A_d x[k] + B_d u[k]
  x(:,i+1) = Ad * x(:,i) + Bd * u;
end

% your “measured” error trajectories are still
y_sim = Cd * x;   % (or store y inside the loop)


figure;
for k = 1:Nsamp
  %––– 1) sample the uncertain robot model only:
  Gk = usample(G_unc, 1);
  
  %––– 2) form continuous closed‐loop: y = error states:
  CLc = feedback(Gk, Kmu);       
  
  %––– 3) discretize it:
  CLd = c2d(CLc, Ts, 'zoh');     
  [Acl_d, ~, Ccl_d, ~] = ssdata(CLd);
  
  %––– 4) simulate x[k+1] = Acl_d x[k], y = Ccl_d x:
  nX = size(Acl_d,1);
  x = zeros(nX, numel(t_d));
  x(1:3,1) = x0plant;             % only the first 3 are pose-error
  for i = 1:numel(t_d)-1
    x(:,i+1) = Acl_d * x(:,i);
  end
  y = Ccl_d * x;
  
  %––– 5) plot
  for s = 1:3
    subplot(3,1,s); hold on; grid on;
    plot(t_d, y(s,:), 'LineWidth',1.2);
    ylabel(stateLbl{s});
    if s==1, title('Pose-error convergence (discrete)'); end
    if s==3, xlabel('Time (s)'); end
  end
end




% for s = 1:3
%     subplot(3,1,s);
%     hold on; grid on;
% 
%     for k = 1:Nsamp
%         % 1) Form the discrete‐time closed‐loop LTI model (numerical) 
%         CLk = lft(P_samp(:,:,k), Kmu);  
%         % CLk is an ss object with Ts = Ts, no exogenous inputs
% 
%         % 2) Extract (A_cl, C_cl) from CLk
%         %    We only need A and C because there is no input (free‐response).
%         [Acl, ~, Ccl, ~] = ssdata(CLk);  
%         nX = size(Acl, 1);
% 
%         % 3) Preallocate state‐trajectory and output matrices
%         Nsteps = length(t_d);
%         x     = zeros(nX, Nsteps);   % state vector over time
%         y_sim = zeros(3,  Nsteps);   % we only care about the first 3 outputs
% 
%         % 4) Set the initial state: first 3 states are x0plant, rest are zero
%         x(:,1) = zeros(nX,1);
%         x(1:3,1) = x0plant;
% 
%         % 5) “Free” discrete‐time evolution: x[k+1] = Acl * x[k]
%         for i = 1:(Nsteps - 1)
%             x(:,i+1) = Acl * x(:,i);
%         end
% 
%         % 6) Compute the corresponding outputs: y[k] = Ccl * x[k]
%         y_sim = Ccl * x;  
% 
%         % 7) Plot the s-th output over all time steps
%         plot(t_d, y_sim(s, :), 'LineWidth', 1.2);
%     end
% 
%     ylabel(stateLbl{s});
%     if s == 1
%         title('Pose‐error convergence (discrete‐time, manual for‐loop)');
%     end
%     if s == 3
%         xlabel('Time (s)');
%     end
% end
% 




%%
% figure; hold on;
% for k = 1:Nsamp
%     CLk  = lft(P_samp(:,:,k),Kmu);     % close each sampled plant
%     nX   = size(CLk.A,1);              % plant+controller states
%     x0   = zeros(nX,1);  x0(1:3)=x0plant;
%     y_sim = initial(CLk,x0,t);         % [e_x;e_y;e_theta]
% 
%    for s = 1:3                  % loop over states
%        hold on
%         plot(t, y_sim(:,s));
%     end
% end
% xlabel('Time (s)'); ylabel('e_\theta (rad)');
% title('Heading‑error convergence (random uncertainty samples)');
% grid on; hold off;

%% Save controller
tolerance = 0.1; 
if abs(theta0_nom - 0) < tolerance
    save K_mu_robot2_right.mat Kmu
elseif abs(theta0_nom - pi/2) < tolerance
    save K_mu_robot2_up.mat Kmu
elseif abs(theta0_nom - pi) < tolerance
    save K_mu_robot2_left.mat Kmu
elseif abs(theta0_nom - 3*pi/2) < tolerance
    save K_mu_robot2_down.mat Kmu
end

disp('Controller saved to K_mu_robot.mat');