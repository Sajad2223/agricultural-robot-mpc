% Define system parameters
v0_nom     = 0.25;   
theta0_nom = 0; 

dv     = ureal('dv',0,'Range',[-0.25  0.25]); 
dtheta = ureal('dtheta',0,'Range',[-0.2   0.2]);

% Nominal value + uncertain value
v0     = v0_nom + dv;
theta0 = theta0_nom + dtheta;

% Define system matrices (A, B, C, D) for a simple state-space system
A = [0, 1, 0;
     0, 0, -v0;
     0, 0, 0];

B = [0; 0; 1];
C = [1, 0, 0];
D = 0;

% Define the state-space system
sys = ss(A, B, C, D);

% Define the initial condition
x0 = [5; 5; 0];  % Initial state [position, velocity, angle]

% Define time vector
t = 0:0.1:10;  % Simulate from 0 to 10 seconds with 0.1s time steps

% Simulate the system response from the initial state using the 'initial' function
y_sim = initial(sys, x0, t);  % y_sim is the system's response

% Plot the results
figure;
plot(t, y_sim, 'LineWidth', 2);
xlabel('Time (seconds)');
ylabel('System Output (y)');
title('System Response from Initial Conditions');
grid on;