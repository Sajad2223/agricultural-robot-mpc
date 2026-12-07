%% rmpc_vs_mpc.m  ––  plain MPC   vs.   tube‑based Robust MPC
clear; clc;
close all; 
rng(1);      
% rng('default')
import casadi.*

%% ---------------- global settings ---------------------------------------
global Ts_MPC Ts_mu N simTime Tsim ...
       Q R v_min v_max w_min w_max ...
       goal Kmu_d A_c B_c C_c D_c
Ts_MPC = 0.2;             % outer sampling [s]
Ts_mu  = 0.02;            % inner sampling [s]  (µ‑controller)
N      = 10;              % prediction horizon → 2 s
simTime= 25;              % total time [s]
Tsim   = simTime / Ts_MPC;

Q = diag([1 1 0.1]);
R = diag([0.1 0.1]);

v_min = 0;  v_max = 0.5;
w_min = -0.2; w_max = 0.2;

goal  = [1.7; 5; pi/2];        % single final waypoint

load K_mu_robot.mat       % gives continuous Kmu (µ‑synthesis controller)
Kmu_d  = c2d(Kmu,Ts_mu,'zoh');
[A_c,B_c,C_c,D_c] = ssdata(Kmu_d);

%% ---------------- helper function ---------------------------------------
simout_MPC  = simulate_run(0);           % plain MPC
simout_RMPC = simulate_run(1);           % robust MPC with inner loop

%% ---------- trajectory figure (updated order & colours) -----------------
figure; clf; hold on; box on; axis equal; grid on;
% title('MPC vs. Robust MPC – closed‑loop trajectories'); 

% reusable colour variables
blu  = [0.00 0.45 0.74];   % royal‑blue
gry  = [0.30 0.30 0.30];   % dark‑grey
org  = [0.93 0.49 0.13];   % dark‑orange
cyn  = [0.35 0.85 1.00];   % light‑cyan
lorg = [1.00 0.70 0.40];   % <-- light‑orange for MPC measurement


% 0) Image load
% img = imread('Farm_zoomed.jpg');
img = imread('Big_ARG.jpg');
imshow(img, 'XData', [0, 20.5], 'YData', [0, 49.36]); 
axis on; hold on;
% 
% N = 480;
% fid = fopen('point2.txt');
% C = textscan(fid,'%d %d');
% ptempx=C{1,1};
% ptempy=C{1,2};
% points=[ptempx,ptempy];
% for i=1:N
%     hold on;
%     x=points(i,1)/62.5;
%     y=points(i,2)/62.5;
%     str=num2str(i);
%     textColor = 'black';
%     textBackground = 'black';
%      centers = [double(x) double(y)+0.1];
%     radii = 0.1;
%     filledCircle(centers,radii,'red')   
%     text(double(x-18),double(y+2),str,'FontSize',10,'Color',textColor);
%     filledCircle(centers,radii,'red') 
%     if i==461
%     filledCircle(centers,radii,'red')    
%     end
%     if i==20
%     filledCircle(centers,radii,'red')  
%     end
%     text(double(x-18),double(y+2),str,'FontSize',10,'Color',textColor);
% end

hold on

% 1) MPC measurments – Light orang dots
scatter(simout_MPC.x_meas(1,:), simout_MPC.x_meas(2,:), ...
        12, lorg, 'filled', ...
        'MarkerFaceAlpha',0.8,'MarkerEdgeAlpha',0.8, ...
        'DisplayName','Plain NMPC measurements');
% 3) measurement cloud – cyan dots (semi‑transparent)
scatter(simout_RMPC.x_meas(1,:), simout_RMPC.x_meas(2,:), ...
        12, cyn, 'filled', ...
        'MarkerFaceAlpha',0.4,'MarkerEdgeAlpha',0.4, ...
        'DisplayName','Robust NMPC measurements');


% 2) plain MPC actual – orange dash‑dot
plot(simout_MPC.x(1,:),      simout_MPC.x(2,:), ...
     'Color',org, 'LineStyle','-.', 'LineWidth',2.0, ...
     'DisplayName','Plain NMPC');


% 4) **RMPC actual – blue solid (drawn LAST → on top)**
plot(simout_RMPC.x(1,:),     simout_RMPC.x(2,:), ...
     'Color',blu, 'LineStyle','-', 'LineWidth',2.4, ...
     'DisplayName','Robust NMPC');

xlabel('$x$ (m)','Interpreter','latex','FontSize',14)
ylabel('$y$ (m)','Interpreter','latex','FontSize',14)
% title('MPC vs.\ Robust MPC — Closed‑Loop Paths','FontSize',16)
legend('Location','northeast');
ylim([0,12])
xlim([0,9])

%% ---------------- control inputs figure ---------------------------------
figure; clf;
subplot(2,1,1); hold on; grid on;
stairs(simout_MPC.t,  simout_MPC.u(1,:), 'k-.', 'LineWidth',1.2, 'Color',org);
stairs(simout_RMPC.t_fast, simout_RMPC.u(1,:), 'b-' , 'LineWidth',1.2, 'Color',blu);
% ylabel('v [m/s]');
% title('Control input  v');
ylabel('$v\,$[m/s]','Interpreter','latex','FontSize',14)
legend('Plain NMPC','Robust NMPC','Location','best');

subplot(2,1,2); hold on; grid on;
stairs(simout_MPC.t,  simout_MPC.u(2,:), 'k-.', 'LineWidth',1.2, 'Color',org);
stairs(simout_RMPC.t_fast, simout_RMPC.u(2,:), 'b-' , 'LineWidth',1.2, 'Color',blu);
% ylabel('\omega [rad/s]'); xlabel('Time [s]');
ylabel('$\omega\,$[rad/s]','Interpreter','latex','FontSize',14)
xlabel('Time $t\,$[s]','Interpreter','latex','FontSize',14)
% title('Control input  \omega');


%% ========================================================================
%% =============== nested simulation function =============================
function out = simulate_run(RMPC)
import casadi.*
global Ts_MPC Ts_mu N simTime Tsim ...
       Q R v_min v_max w_min w_max ...
       goal Kmu_d A_c B_c C_c D_c
    

    %% 2) Define your uncertain robot model exactly as before
        v0_nom     = 0.5;
        theta0_nom = pi;
        
        dv     = ureal('dv',0,'Range',[-0.6  0.6]);
        dtheta = ureal('dtheta',0,'Range',[-0.2   0.2]);
        
        s0 = sin(theta0_nom);
        c0 = cos(theta0_nom);
        
        A_unc = [ 0, 0, -v0_nom*s0*(1+dv) - v0_nom*c0*dtheta;
                  0, 0,  v0_nom*c0*(1+dv) - v0_nom*s0*dtheta;
                  0, 0,  0 ];
        B_unc = [ (c0 - s0*dtheta), 0;
                  (s0 + c0*dtheta), 0;
                  0,                 1 ];
        C_unc = eye(3);
        D_unc = zeros(3,2);
        G_unc = uss(A_unc, B_unc, C_unc, D_unc);
        Gk   = usample(G_unc,1);
        Gkd  = c2d(Gk, Ts_mu, 'zoh');
        Ad   = Gkd.A; Bd   = Gkd.B;
        Cd   = Gkd.C(1:3,:); Dd = Gkd.D(1:3,:);

    % ------------ build CasADi models -----------------------------------
    x  = SX.sym('x',3);  u = SX.sym('u',2);
    x_next_MPC  = [ x(1)+Ts_MPC*u(1)*cos(x(3));
                    x(2)+Ts_MPC*u(1)*sin(x(3));
                    x(3)+Ts_MPC*u(2) ];
    f_MPC  = Function('f_MPC',{x,u},{x_next_MPC});

    x_next_mu   = [ x(1)+Ts_mu *u(1)*cos(x(3));
                    x(2)+Ts_mu *u(1)*sin(x(3));
                    x(3)+Ts_mu *u(2) ];
    f_mu   = Function('f_mu',{x,u},{x_next_mu});
    Ninner = round(Ts_MPC/Ts_mu);
    u_mu_hist = [];
    % ---------- build one‑step NMPC problem -----------------------------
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

    nX = 3*(N+1);  nU = 2*N;
    lbx = -inf(nX+nU,1); ubx =  inf(nX+nU,1);
    for k = 1:N                       % input bounds
        lbx(nX+2*k-1) = v_min; ubx(nX+2*k-1) = v_max;
        lbx(nX+2*k  ) = w_min; ubx(nX+2*k  ) = w_max;
    end
    lbg = zeros(3*(N+1),1);  ubg = lbg;

    % ------------- simulation -------------------------------------------
    x_act = [1.7;1;pi/2];
    x_meas = x_act;
    x_nom_hist = []; x_meas_hist = [];; x_hist = [x_act]; u_hist = [];
    x_meas_hist = [ x_meas_hist x_act];
    xC = zeros(size(A_c,1),1);
    mpciter = 0;
    reached = 0;
    % while(norm((x_act-[5,0,0]),2) > 1e-2 && mpciter < Tsim)
    % while (((norm((x_act(1:2)-goal(1:2)),2) > 0.05)) && mpciter < Tsim)

    % end   
   
    for it = 0:Tsim-1
        ref_path = repmat(goal,1,N+1);       % static waypoint
        Pval = [x_meas ; ref_path(:)];

        % warm start
        init = zeros(nX+nU,1); init(1:3) = x_act;

        sol  = solver('x0',init,'lbx',lbx,'ubx',ubx,...
                      'lbg',lbg,'ubg',ubg,'p',Pval);
        sol  = full(sol.x);
        Xsol = reshape(sol(1:nX),3,[]);
        Usol = reshape(sol(nX+1:end),2,[]);

        x_nom = Xsol(:,1);      u_nom = Usol(:,1);
        x_nom_hist = [x_nom_hist x_nom];
        meas_noise = 0.1*randn(3,1);
        x_meas = x_act;
        if RMPC          % ---------- robust inner loop -------------
            for j = 1:Ninner
                meas_noise = 0.1*randn(3,1);
                x_meas = x_act; 
                theta_nom = x_nom(3);
                x_nom = goal;
                e =  -(x_meas - x_nom);

                % e      = (x_meas - x_nom);
                xC     = A_c*xC + B_c*e;
                u_mu   = C_c*xC + D_c*e;
                
                u_mu_hist = [u_mu_hist, u_mu];
                
                % u_appl = saturate(u_mu);
                u_appl = u_mu;
                if ((norm((x_act(1:2)-goal(1:2)),2) < 0.05) || reached)
                    u_appl = [0;0];
                    reached=1;
                    meas_noise = [0;0;0];
                end
                % x_act  = full(f_mu(x_act,u_appl));
                x_act = Ad * x_act + Bd * u;
                % logs
                x_hist      = [x_hist x_act];
                x_meas_hist = [x_meas_hist x_meas];
                u_hist      = [u_hist u_appl];
                x_nom       = full(f_mu(x_nom,u_nom));
            end
        else              % ---------- plain MPC ---------------------
            
            u_appl     = saturate(u_nom);
             if ((norm((x_act(1:2)-goal(1:2)),2) < 0.15) || reached)
                    u_appl = [0;0];
                    reached=1;
                    meas_noise = [0;0;0];
                    x_meas = x_act;
                end
            x_act      = full(f_MPC(x_meas,u_appl));

            x_hist = [x_hist x_act];
            u_hist = [u_hist u_appl];
            x_meas_hist = [x_meas_hist (x_act+meas_noise)];
        end
        mpciter = mpciter +1;
    end

    % ------------- package outputs --------------------------------------
    out.x       = x_hist;
    out.u       = u_hist;
    out.x_nom   = x_nom_hist;
    out.x_meas  = x_meas_hist;
    out.t       = (0:size(u_hist,2)-1)*Ts_MPC;
    out.t_fast  = (0:size(u_hist,2)-1)*Ts_mu;   % fast grid (RMPC)
end

%% --------------- helper -------------------------------------------------
function u = saturate(u)
    global Ts_MPC Ts_mu N simTime Tsim ...
       Q R v_min v_max w_min w_max ...
       goal Kmu_d A_c B_c C_c D_c
    u(1) = min(max(u(1),v_min),v_max);
    u(2) = min(max(u(2),w_min),w_max);
end