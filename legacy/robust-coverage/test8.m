clear; clc; close all;


v0_nom     = 0.25;   
theta0_nom = 1.5*pi; 

dv     = ureal('dv',0,'Range',[-0.25  0.25]); 
dtheta = ureal('dtheta',0,'Range',[-0.2   0.2]);

% nominnal value + uncertain vlue
v0     = v0_nom* + dv;
theta0 = theta0_nom + dtheta;

s0 = sin(theta0_nom);
c0 = cos(theta0_nom);

A_unc = [ 0, 0,  -v0_nom*s0*(1+dv)-v0_nom*c0*dtheta;
          0, 0,   v0_nom*c0*(1+dv)-v0_nom*s0*dtheta;
          0, 0,    0                        ];

% % Uncertain linear model
% A_unc = [ 0 0    -v0 *(c0-s0*dtheta);    % -v0 sin(θ) ≈ -v0 θ
%               0 0     v0 *(s0+c0*dtheta);    % v0 cos(θ) ≈ v0
%               0 0     0 ];
          
    % Define B matrix
B_unc = [ (c0-s0*dtheta)  0 ;
          (s0+c0*dtheta)  0 ;
           0  1 ];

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

%Robustness checks
CL_unc = lft(P_aug,Kmu);  % closed loop with uncertainty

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
t       = 0:0.01:30;  
stateLbl = {'x  (m)', 'y  (m)', '\theta  (rad)'};

figure;

for s = 1:3                  
    subplot(3,1,s); hold on; grid on;
    for k = 1:Nsamp
        CLk = lft(P_samp(:,:,k),Kmu);
        x0  = zeros(size(CLk.A,1),1);
        x0(1:3) = x0plant;

        [y_sim,tout] = initial(CLk,x0,t);       
        plot(tout, y_sim(:,s));  
    end
    ylabel(stateLbl{s});
    if s == 1, title('Pose‑error convergence (random uncertainty samples)'); end
    if s == 3, xlabel('Time (s)'); end
end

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

%% 8) Save controller
tolerance = 0.1; 
if abs(theta0_nom - 0) < tolerance
    save K_mu_robot1.mat Kmu
elseif abs(theta0_nom - pi/2) < tolerance
    save K_mu_robot2.mat Kmu
elseif abs(theta0_nom - pi) < tolerance
    save K_mu_robot3.mat Kmu
elseif abs(theta0_nom - 3*pi/2) < tolerance
    save K_mu_robot4.mat Kmu
end

disp('Controller saved to K_mu_robot.mat');