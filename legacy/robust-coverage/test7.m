%% mu_synth_robot.m
% μ‑synthesis for a linearized nonholonomic robot
clear; clc; close all;

%% 1) Nominal parameters
v0     = 1.0;    % nominal forward speed
theta0 = 0.0;    % nominal heading

%% 2) Define uncertainties
% velocity uncertainty ±20%, heading uncertainty ±0.2 rad
dv     = ureal('dv',   0, 'Range', [-0.2 0.2]);
dtheta = ureal('dtheta',0, 'Range', [-0.2 0.2]);

%% 3) Build uncertain state‑space model G







s0 = sin(theta0);
c0 = cos(theta0);

%% 2) Build A_unc with first‐order Taylor on θ
A_unc = [ 0, 0,  -v0*s0*(1+dv)   - v0*c0*dtheta;
          0, 0,   v0*c0*(1+dv)   - v0*s0*dtheta;
          0, 0,    0                        ];

%% 3) And similarly B_unc (first column is cos(θ) ≈ c0 - s0*dtheta; second is exact)
B_unc = [ c0 - s0*dtheta,  0;
          s0 + c0*dtheta,  0;
                0,          1 ];
C     = eye(3);
D     = zeros(3,2);

G = ss(A_unc, B_unc, C, D);
G.InputName  = {'v_cmd','omega_cmd'};
G.OutputName = {'x','y','theta'};

%% 4) Choose weighting functions
s  = tf('s');
Wp = (s/5 + 1)/(s + 0.01);    % weight on tracking error
Wu = (s/10 + 1)/(s + 100);    % weight on control effort

%% 5) Form the augmented plant P
% [z1; z2; y] = P * [w; u]
%   z1 = Wp*(y - 0)   (error)
%   z2 = Wu*u         (effort)
P = augw(G, Wp, Wu, []);

%% 6) μ‑synthesis via D–K iteration
nmeas = 3;   % # of measurements (size of y)
nctrl = 2;   % # of controls     (size of u)
opts  = dksynOptions('Display','on');

[K,CL,gamma,info] = dksyn(P, nmeas, nctrl, opts);
fprintf('Achieved μ‑performance γ = %.3f\n', gamma);

%% 7) Robustness analysis
[stabmarg, destabunc, reportRS] = robuststab(CL);

% Print the lower‐ and upper‐bounds
fprintf('\nRobust stability margin lower bound: %.3f\n', stabmarg.LowerBound);
fprintf('Robust stability margin upper bound: %.3f\n', stabmarg.UpperBound);

% And still show the detailed report
disp(reportRS);




[perf, perffreq, reportRP] = robustperf(CL);

% Print the lower‐ and upper‐bounds on performance
fprintf('\nRobust performance lower bound: %.3f\n', perf.LowerBound);
fprintf('Robust performance upper bound: %.3f\n', perf.UpperBound);

% Show the detailed report
disp(reportRP);

%% 8) Plot structured singular values of the sensitivity loop
figure;
% Compute the loop sensitivities
loops = loopsens(G, K);

% Choose the block structure [Δv; Δθ] → 2×2
mussvOpts = [1 1; 1 1];

% Plot μ{So(jω)}
figure;

mussvPlot = mussv(loops.So, mussvOpts);
bode(mussvPlot);
title('Structured Singular Values of Output Sensitivity (So)');

%% 9) Time‑domain check under random uncertainty samples

% Draw 8 random samples of the uncertain plant
usamples = usample(G, 8);

figure; hold on;
for i = 1:5
    % extract the i-th sample (double LTI)
    Gs  = usamples(:,:,i);
    % form the closed‑loop LTI with your controller
    CLs = lft(Gs, K);
    % plot the step response of the 3 outputs to a unity step on each input
    step(CLs);
end
hold off;

legend('Sample 1','Sample 2','Sample 3','Sample 4','Sample 5');
title('Step Responses under Uncertainty');