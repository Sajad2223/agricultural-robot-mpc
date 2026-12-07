
function cost = tube_mpc_cost(x0, xf)
    % Tube-based Robust MPC Cost Calculation for a Nonholonomic Robot
    % Inputs: x0 - Initial state [x; y; theta]
    %         xf - Target state [x; y; theta]
    % Output: cost - Total cost of traveling from x0 to xf
    
    import casadi.*

    %% Parameters
    T = 0.1;        % Sampling time
    N = 20;         % Horizon
    nx = 3;         % [x, y, theta]
    nu = 2;         % [v, omega]
    sim_time = 50;  % Maximum simulation steps

    %% System Dynamics
    x = SX.sym('x', nx);
    u = SX.sym('u', nu);

    xdot = [x(1) + T*u(1)*cos(x(3));
            x(2) + T*u(1)*sin(x(3));
            x(3) + T*u(2)];
    
    f = Function('f', {x, u}, {xdot});

    %% Linearized model for LQR
    A = [1, 0, -T;
         0, 1,  T;
         0, 0,  1];

    B = [T, 0;
         0, 0;
         0, T];

    Qe = 0.1 * eye(nx);
    Re = 0.1 * eye(nu);
    [K_lqr,~,~] = dlqr(A, B, Qe, Re);

    %% MPC Weights
    Q = diag([5, 5, 0.1]);
    R = diag([0.1, 0.1]);

    %% Constraints (tightened)
    u_min = [-1.0; -1.0];
    u_max = [1.0; 1.0];

    %% CasADi MPC Problem
    ubar = SX.sym('ubar', nu, N);
    xbar = SX.sym('xbar', nx, N+1);
    x_var = SX.sym('x_var', nx);
    x_ref = SX.sym('x_ref', nx);

    cost_fn = 0;
    g = [];
    xbar(:,1) = x_var;

    for k = 1:N
        xbar(:,k+1) = f(xbar(:,k), ubar(:,k));
        cost_fn = cost_fn + (xbar(:,k)-x_ref)'*Q*(xbar(:,k)-x_ref) + ubar(:,k)'*R*ubar(:,k);
        g = [g;
             ubar(:,k) - u_min;
             u_max - ubar(:,k)];
    end
    cost_fn = cost_fn + (xbar(:,N+1)-x_ref)'*Q*(xbar(:,N+1)-x_ref);

    opts = struct('ipopt', struct('print_level', 0, 'tol', 1e-6), 'print_time', false);
    nlp = struct('x', ubar(:), 'f', cost_fn, 'g', g, 'p', [x_var; x_ref]);
    solver = nlpsol('solver', 'ipopt', nlp, opts);

    %% Simulation
    x_sim = x0;
    total_cost = 0;

    for t = 1:sim_time
        x_curr = x_sim(:,end);
        sol = solver('x0', zeros(nu*N,1), ...
                     'p', [x_curr; xf], ...
                     'lbg', zeros(size(g)), ...
                     'ubg', inf*ones(size(g)));
        ubar_opt = full(reshape(sol.x, nu, N));
        ubar0 = ubar_opt(:,1);
        xbar0 = full(f(x_curr, ubar0)); % Predict next nominal state
        u_applied = ubar0 + K_lqr * (x_curr - xbar0);  % Tube feedback

        w = 0.01 * randn(nx, 1);  % Disturbance
        x_next = full(f(x_curr, u_applied)) + w;
        x_sim = [x_sim, x_next];

        stage_cost = (x_curr - xf)'*Q*(x_curr - xf) + u_applied'*R*u_applied;
        total_cost = total_cost + stage_cost;

        if norm(x_next(1:2) - xf(1:2)) < 0.1  % Stop if close to target
            break;
        end
    end

    cost = total_cost;
end
