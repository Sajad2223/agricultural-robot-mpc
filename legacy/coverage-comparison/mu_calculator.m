clear; clc; close all;


% list of the 4 nominal headings you want to sweep
theta_nom_list = [ 0, pi/2, pi, 3*pi/2 ];
% corresponding file–names (or generate them on the fly)
file_names = { 'K_mu_robot1_right.mat', ...
               'K_mu_robot1_up.mat', ...
               'K_mu_robot1_left.mat', ...
               'K_mu_robot1_down.mat' };

for idx = 1 : numel(theta_nom_list)
  theta0_nom = theta_nom_list(idx);
  v0_nom     = 1;

  % define your uncertainty
  dv     = ureal('dv',0,'Range',[-1  1]); 
  dtheta = ureal('dtheta',0,'Range',[-0.2   0.2]);

  % nominal + uncertainty
  v0     = v0_nom + dv;
  theta0 = theta0_nom + dtheta;

  s0 = sin(theta0_nom);
  c0 = cos(theta0_nom);

  A = [];

  % rebuild the uncertain plant
  A_unc = [ 0, 0,  -v0_nom*s0*(1+dv)-v0_nom*c0*dtheta;
            0, 0,   v0_nom*c0*(1+dv)-v0_nom*s0*dtheta;
            0, 0,    0                        ];
  B_unc = [ (c0-s0*dtheta)  0 ;
            (s0+c0*dtheta)  0 ;
             0  1 ];
  C_unc = eye(3);
  D_unc = zeros(3,2);
  G_unc = uss(A_unc,B_unc,C_unc,D_unc);

  % weights
  s       = tf('s');
  Wp_siso = makeweight(150, 0.5, 0.01);
  Wu_siso = makeweight(0.1, 10, 20);
  Wp = blkdiag(Wp_siso, Wp_siso, Wp_siso); 
  Wu = blkdiag(Wu_siso, Wu_siso);

  % build augmented plant & run μ–synthesis
  P_aug = augw(G_unc, Wp, Wu, []);
  nmeas = 3; nctrl = 2;
  fprintf('\nHeading = %.2f rad → Running musyn ...\n', theta0_nom);
  [Kmu,muBound,DKinfo] = musyn(P_aug,nmeas,nctrl);
  fprintf('   Best μ upper‑bound: %.3f\n',muBound);

  % (you can keep your robustness checks and time‐domain tests here…)

  % finally save with the right name:
  save( file_names{idx}, 'Kmu' );
  fprintf('  ⇒ Saved controller to %s\n', file_names{idx} );
end

disp('All 4 controllers generated.');
