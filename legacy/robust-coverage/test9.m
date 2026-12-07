%% 0)  Setup  (load models, discretise, pick sizing)
import casadi.*

Ts   = 0.05;           % MPC sample time (s)
N    = 20;             % horizon length
load K_mu_robot.mat    % brings Kmu (continuous SS) into workspace
% load plant_lin.mat     % bring A,B,C,D (continuous) of linearised robot
G_nom            = G_unc.NominalValue;   % use earlier uncertain model
[A,B,C,D]        = ssdata(G_nom);        % continuous‑time matrices
% --- Continuous‑time inner‑loop closed model ---------------------------
Acl = A + B*Kmu.D;     % <‑– static F‑matrix of µ‑controller (to build tube)
Ad  = expm(A*Ts);      % discrete plant
Bd  = integral(@(tau)expm(A*tau),0,Ts,'ArrayValued',true)*B;

% --- constraints (boxes for demo) --------------------------------------
xLim = [10 ; 10 ; 5];          % |e_x|,|e_y|,|e_theta|  (m,rad)
uLim = [1.5 ; 2.0];                % |v_cmd|, |omega_cmd|   (m/s, rad/s)

%% 1)  Offline tube 𝒵 for error dynamics  e⁺ = Acl e + w
% simple box RPI via fixed‑point iteration (use proper toolbox for tight set)
wBox = [0.2 ; 0.2 ; 0.05];      % bounded disturbance after µ‑loop
Z    = wBox;                       % start with disturbance set
for k = 1:100          % iterate Minkowski sum until converge
    Z_new = wBox + abs(Acl)*Z;     
    if max(abs(Z_new - Z))<1e-4, break; end
    Z = Z_new;
end
disp("Tube half‑sizes:"); disp(Z);

%% 2)  Derive **tightened** constraint boxes
xTight = xLim - Z;                     % X ⊖ 𝒵
uTight = uLim - abs(Kmu.D)*Z;          % U ⊖ Kµ𝒵
assert(all(xTight>0) && all(uTight>0),"Tightening killed feasibility!");

%% 3)  CasADi MPC build  (once, offline)
nx = size(A,1);  nu = size(B,2);
opti = Opti();                        % optimisation container

X  = opti.variable(nx,N+1);
U  = opti.variable(nu,N);
x0_p   = opti.parameter(nx,1);        % measured state
xref_p = opti.parameter(nx,1);        % desired pose

Q = diag([100,100,20]);  R = diag([1,1]);  P = Q;   % cost weights

% initial constraint
opti.subject_to( X(:,1) == x0_p );

% horizon dynamics + constraints
for k = 1:N
    opti.subject_to( X(:,k+1) == Ad*X(:,k) + Bd*U(:,k) );
    opti.subject_to( -xTight <= X(:,k) <=  xTight );
    opti.subject_to( -uTight <= U(:,k) <=  uTight );
end
opti.subject_to( -xTight <= X(:,N+1) <= xTight );    % terminal tube

% quadratic cost
obj = 0;
for k = 1:N
    obj = obj + (X(:,k)-xref_p)'*Q*(X(:,k)-xref_p) + U(:,k)'*R*U(:,k);
end
obj = obj + (X(:,N+1)-xref_p)'*P*(X(:,N+1)-xref_p);
opti.minimize(obj);

% solver settings
opti.solver('ipopt');   % any CasADi‑supported QP solver



%% 4)  Online closed‑loop simulation / control
x_real  = [4;4;0.2];    % true initial pose error
xref    = [0;0;0];      % regulate to zero
Tsim    = 5;  steps = round(Tsim/Ts);

Kmu_d = c2d(Kmu , Ts , 'tustin');     % or 'zoh' if preferred
[A_c,B_c,C_c,D_c] = ssdata(Kmu_d);
nc = size(A_c,1);                     % controller state dimension

% --- init --------------------------------------------------------------
x_c = zeros(nc,1);  


hist = zeros(nx,steps+1);  hist(:,1)=x_real;
for k = 1:steps
    % set parameters & solve MPC
    opti.set_value(x0_p, x_real);
    opti.set_value(xref_p, xref);
    sol = opti.solve();
    u_nom   = sol.value(U(:,1));
    x_nom   = sol.value(X(:,1));
    
    % simulate one step of true plant (+disturbance)
    w       = (2*rand(nx,1)-1).*wBox;          % random bounded w
    x_real  = Ad*x_real + Bd*u_appl + w;       % open‑loop sim here
    % 4.2 inner µ‑controller (dynamic)
    e       = x_real - x_nom;
    u_mu   = C_c*x_c + D_c*e;
    x_c    = A_c*x_c + B_c*e;         % update state

    % µ‑inner‑loop correction
    
    u_appl  = u_nom + u_mu;            
    % (if you need the full dynamic Kµ, run it as a separate SS block)
    

    
    hist(:,k+1)=x_real;
end

% quick plot
figure; subplot(3,1,1); plot((0:steps)*Ts,hist(1,:)); ylabel('x');
subplot(3,1,2); plot((0:steps)*Ts,hist(2,:)); ylabel('y');
subplot(3,1,3); plot((0:steps)*Ts,hist(3,:)); ylabel('\theta'); xlabel('time');