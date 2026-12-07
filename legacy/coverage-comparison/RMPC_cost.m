
function cost = RMPC_cost(x0, xf, robIdx)
rng(1);
import casadi.*

Ts_MPC   = 0.2;   
Ts_mu = 0.02;
N    = 10;
simTime = 30; %second
Tsim = simTime/Ts_MPC;      


% v_min     = 0;
% v_max     = 0.5;        
% omega_min = -0.2;
% omega_max =  0.2;    

tolerance = 0.1; 

if robIdx==2

    Q = diag(2*[1, 1, 0.1]); 
    R = diag([0.1, 0.1]); 

    v_min     = 0;
    v_max     = 0.5;        
    omega_min = -0.2;
    omega_max =  0.2;    

    if abs(x0(3) - 0) < tolerance
        load K_mu_robot1_right.mat
    elseif abs(x0(3) - pi/2) < tolerance
        load K_mu_robot1_up.mat
    elseif abs(x0(3) - pi) < tolerance
        load K_mu_robot1_left.mat
    elseif abs(x0(3) - 3*pi/2) < tolerance
        load K_mu_robot1_down.mat
    end
end

if robIdx==1
    Q = diag([1, 1, 0.1]); 
    R = diag([0.1, 0.1]); 

    v_min     = 0;
    v_max     = 1;        
    omega_min = -0.2;
    omega_max =  0.2;
    if abs(x0(3) - 0) < tolerance
        load K_mu_robot2_right.mat
    elseif abs(x0(3) - pi/2) < tolerance
        load K_mu_robot2_up.mat
    elseif abs(x0(3) - pi) < tolerance
        load K_mu_robot2_left.mat
    elseif abs(x0(3) - 3*pi/2) < tolerance
        load K_mu_robot2_down.mat
    end
end

% K = [-0.5,  0   , -0.1;    % gain for v correction from error in [x, y, theta]
%       0   , -0.5, -0.1];   % gain for omega correction
% 
% epsilon = [0.05; 0.05; 0.02]; 
% 
% d1 = abs(K(1,1))*epsilon(1) + abs(K(1,2))*epsilon(2) + abs(K(1,3))*epsilon(3);
% d2 = abs(K(2,1))*epsilon(1) + abs(K(2,2))*epsilon(2) + abs(K(2,3))*epsilon(3);
% d_tight = [d1; d2];

v_min_tight     = v_min ;%+ d_tight(1);
v_max_tight     = v_max ;%- d_tight(1);
omega_min_tight = omega_min;% + d_tight(2);
omega_max_tight = omega_max;% - d_tight(2);

x_sym = SX.sym('x', 3); 
u_sym = SX.sym('u', 2); 

x_next = [ x_sym(1) + Ts_MPC*u_sym(1)*cos(x_sym(3));
           x_sym(2) + Ts_MPC*u_sym(1)*sin(x_sym(3));
           x_sym(3) + Ts_MPC*u_sym(2) ];
       
f = Function('f', {x_sym, u_sym}, {x_next});

X = SX.sym('X', 3, N+1);
U = SX.sym('U', 2, N);

P = SX.sym('P', 3 + 3*(N+1));

objective = 0;
g = []; 

g = [g; X(:,1) - P(1:3)];

for k = 1:N
    ref_k = P(3*k+1 : 3*k+3);
    
    objective = objective + (X(:,k) - ref_k)'*Q*(X(:,k) - ref_k) + U(:,k)'*R*U(:,k);
    
    x_next_pred = f(X(:,k), U(:,k));
    g = [g; X(:,k+1) - x_next_pred];
end

ref_terminal = P(end-2:end);
objective = objective + (X(:,N+1) - ref_terminal)'*Q*(X(:,N+1) - ref_terminal);

OPT_variables = [reshape(X, 3*(N+1), 1); reshape(U, 2*N, 1)];
nX = 3*(N+1);
nU = 2*N;

lbz = -inf*ones(nX+nU,1);
ubz =  inf*ones(nX+nU,1);

for k = 1:N
    idx_v     = nX + 2*(k-1) + 1;
    idx_omega = nX + 2*(k-1) + 2;
    lbz(idx_v)     = v_min_tight;
    ubz(idx_v)     = v_max_tight;
    lbz(idx_omega) = omega_min_tight;
    ubz(idx_omega) = omega_max_tight;
end

lbg = zeros(3*(N+1), 1);
ubg = zeros(3*(N+1), 1);

nlp_prob = struct('f', objective, 'x', OPT_variables, 'g', g, 'p', P);

opts = struct;
opts.ipopt.print_level = 0;
opts.print_time = false;

solver = nlpsol('solver', 'ipopt', nlp_prob, opts);

x_actual = x0;

ref = repmat(xf, 1, N+1);

x_history = x_actual;
u_history = [];

x_nom_hist = [];
x_meas_history = [];
Kmu_d = c2d(Kmu , Ts_mu , 'tustin'); 
[A_c,B_c,C_c,D_c] = ssdata(Kmu_d);
nc = size(A_c,1);                     % controller state dimension
x_c = zeros(nc,1);  


% For inner loop with faster Ts
x_sym = SX.sym('x',3);   u_sym = SX.sym('u',2);
x_next_fast = [ x_sym(1) + Ts_mu*u_sym(1)*cos(x_sym(3));
                x_sym(2) + Ts_mu*u_sym(1)*sin(x_sym(3));
                x_sym(3) + Ts_mu*u_sym(2) ];
f_fast = Function('f_fast',{x_sym,u_sym},{x_next_fast});
N_inner  = round(Ts_MPC/Ts_mu); 
RMPC = 1;
mpciter = 0;
stage_cost = 0;
total_cost = 0;
while(norm((x_actual-[5,5,0]),2) > 1e-2 && mpciter < Tsim)
    P_val = [x_actual; reshape(ref, 3*(N+1), 1)];
    
    X0_guess = repmat(x_actual, 1, N+1);
    U0_guess = zeros(2, N);
    init_guess = [reshape(X0_guess, [], 1); reshape(U0_guess, [], 1)];
    
    sol = solver('x0', init_guess, 'lbx', lbz, 'ubx', ubz, ...
        'lbg', lbg, 'ubg', ubg, 'p', P_val);
    sol_value = full(sol.x);
    
    X_sol = reshape(sol_value(1:nX), 3, N+1);
    U_sol = reshape(sol_value(nX+1:end), 2, N);
    u_nom = U_sol(:,1);
    x_nom = X_sol(:,1);
    x_nom_hist = [x_nom_hist, x_nom];
    
    if RMPC
        for j = 1:N_inner
        noise = 0.1 * randn(3,1); 
        x_meas    = x_actual + noise;             % what the controller sees
    
        % error and μ‑controller state update
        e      = x_meas - x_nom;                  % tracking‑tube error
        u_mu   = C_c*x_c + D_c*e;
        x_c    = A_c*x_c + B_c*e;
    
        % overall input = nominal + μ‑correction     (and saturation)
        u_appl = u_nom + u_mu;
        u_appl(1) = min(max(u_appl(1),v_min)   ,v_max);
        u_appl(2) = min(max(u_appl(2),omega_min),omega_max);
    
        % propagate *plant* and *nominal* model at Ts_mu
        stage_cost = (x_actual - xf)'*Q*(x_actual - xf) + u_appl'*R*u_appl;
        total_cost = total_cost + stage_cost;
        x_actual = full(f_fast(x_actual,u_appl)); % real plant state
        x_history  = [x_history , x_actual];
        x_meas_history = [x_meas_history, x_meas];
        u_history  = [u_history , u_appl ];
        x_nom    = full(f_fast(x_nom   ,u_nom )); % advance reference tube
        end
    else
    u_applied = u_nom;
    noise = 0.1 * randn(3,1); 
    x_actual = full(f(x_actual + noise, u_applied));
    x_history = [x_history, x_actual];
    u_history = [u_history, u_applied];
    end
    
    

    % x_actual = x_nom + noise;
    
    % e       = x_actual - x_nom;
    % u_mu   = C_c*x_c + D_c*e;
    % x_c    = A_c*x_c + B_c*e;         % update state

    
    % u_applied = u_nom+ u_mu; 
    % % + K*(x_actual - x_nom);
    % 
    % u_applied(1) = min(max(u_applied(1), v_min), v_max);
    % u_applied(2) = min(max(u_applied(2), omega_min), omega_max);
    % 
    % 
    % x_actual = full(f(x_actual, u_applied)) + noise;
    
    % x_history = [x_history, x_actual];
    % u_history = [u_history, u_applied];
    mpciter = mpciter+1;
end

cost = total_cost;
% for t = 1:Tsim
%     P_val = [x_actual; reshape(ref, 3*(N+1), 1)];
% 
%     X0_guess = repmat(x_actual, 1, N+1);
%     U0_guess = zeros(2, N);
%     init_guess = [reshape(X0_guess, [], 1); reshape(U0_guess, [], 1)];
% 
%     sol = solver('x0', init_guess, 'lbx', lbz, 'ubx', ubz, ...
%         'lbg', lbg, 'ubg', ubg, 'p', P_val);
%     sol_value = full(sol.x);
% 
%     X_sol = reshape(sol_value(1:nX), 3, N+1);
%     U_sol = reshape(sol_value(nX+1:end), 2, N);
% 
%     x_nom = X_sol(:,1);
%     x_nom_hist = [x_nom_hist, x_nom];
% 
%     noise = 0.05 * randn(3,1); 
%     x_actual = x_nom + noise;
% 
%     e       = x_actual - x_nom;
%     u_mu   = C_c*x_c + D_c*e;
%     x_c    = A_c*x_c + B_c*e;         % update state
% 
%     u_nom = U_sol(:,1);
%     u_applied = u_nom + u_mu; 
%     % + K*(x_actual - x_nom);
% 
%     u_applied(1) = min(max(u_applied(1), v_min), v_max);
%     u_applied(2) = min(max(u_applied(2), omega_min), omega_max);
% 
% 
%     x_actual = full(f(x_actual, u_applied)) + noise;
% 
%     x_history = [x_history, x_actual];
%     u_history = [u_history, u_applied];
% end

% time_vec = 0:Ts_MPC:(Tsim*Ts_MPC);
% 
% figure;
% plot(x_history(1,:), x_history(2,:), 'b-o','LineWidth',1.5); hold on;
% plot(x_nom_hist(1,:), x_nom_hist(2,:), 'r--','LineWidth',1.5);
% plot(x_meas_history(1,:), x_meas_history(2,:), 'b-o','LineWidth',1.5);
% xlabel('x [m]'); ylabel('y [m]');
% legend('Actual Trajectory','Nominal Trajectory');
% title('Trajectory of the Nonholonomic Robot');
% grid on;



% if RMPC
%     time_vec_fast = (0:length(u_history)-1) * Ts_mu;   % 0.01‑s grid
%     figure;
%     subplot(2,1,1);
%     stairs(time_vec_fast, u_history(1,:), 'LineWidth',1.4);
%     ylabel('v [m/s]'); grid on; title('Control input v');
% 
%     subplot(2,1,2);
%     stairs(time_vec_fast, u_history(2,:), 'LineWidth',1.4);
%     ylabel('\omega [rad/s]'); xlabel('Time [s]');
%     title('Control input \omega'); grid on;
% else
%     figure;
%     subplot(2,1,1);
%     stairs(time_vec(1:end-1), u_history(1,:), 'LineWidth',1.5);
%     ylabel('v [m/s]'); title('Control Input: v');
%     grid on;
%     subplot(2,1,2);
%     stairs(time_vec(1:end-1), u_history(2,:), 'LineWidth',1.5);
%     ylabel('\omega [rad/s]'); xlabel('Time [s]');
%     title('Control Input: \omega');
%     grid on;
end