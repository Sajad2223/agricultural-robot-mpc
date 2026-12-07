function models = fitLocalModels(cfg, frdData)
%FITLOCALMODELS Fit K/((tau1 s+1)(tau2 s+1)) exp(-s Ts/2) to the nominal
% diagonal frequency responses at every grid point and score the fit.
%   models.K, .tau1, .tau2   2 x nv x nk   (channel 1 = speed, 2 = yaw rate)
%   models.fitErr            2 x nv x nk   max relative response error
%   models.conf              nv x nk       confidence chi = 1 - max fit error
w = frdData.freq(:); nv = numel(frdData.speedGrid); nk = numel(frdData.curvGrid);
K = zeros(2, nv, nk); tau1 = K; tau2 = K; fitErr = K;
opts = optimset('Display', 'off', 'TolX', 1e-6, 'TolFun', 1e-10, 'MaxFunEvals', 2000);
for i = 1:nv
    for j = 1:nk
        for ch = 1:2
            g = squeeze(frdData.G(ch, ch, :, 1, i, j));
            sgn = sign(real(g(1)));
            x0 = [log(abs(g(1))), log(0.40), log(0.10)];
            cost = @(x) sum(abs(log(localModel(x, w, cfg.Ts) ./ (sgn*g))).^2);
            x = fminsearch(cost, x0, opts);
            tt = sort(exp(x(2:3)), 'descend');
            K(ch,i,j) = sgn * exp(x(1)); tau1(ch,i,j) = tt(1); tau2(ch,i,j) = tt(2);
            gh = sgn * localModel(x, w, cfg.Ts);
            fitErr(ch,i,j) = max(abs(g - gh) ./ max(abs(g), 1e-6));
        end
    end
end
models = struct('speedGrid', frdData.speedGrid, 'curvGrid', frdData.curvGrid, ...
    'K', K, 'tau1', tau1, 'tau2', tau2, 'fitErr', fitErr, ...
    'conf', max(0, 1 - squeeze(max(fitErr, [], 1))));
end

function g = localModel(x, w, Ts)
s = 1i * w;
g = exp(x(1)) ./ ((exp(x(2))*s + 1) .* (exp(x(3))*s + 1)) .* exp(-s*Ts/2);
end
