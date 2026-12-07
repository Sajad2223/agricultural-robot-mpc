function sel = selectLevel(cfg, env, sel, est)
%SELECTLEVEL Online choice of the envelope-family level, per channel.
%   sel = selectLevel(cfg, env)             initial state (level 0)
%   sel = selectLevel(cfg, env, sel, est)   update from the gain estimator
%
% Channel c (1 traction, 2 turning) may use level l when its lower bound,
% reduced by the largest change the soil can make over the detection
% distance (cfg.est.slope * cfg.est.dDetect), is at least env.etaMin(c, l+1).
% A lower level is adopted at once; a higher level only after it has been
% supported for cfg.est.tUp seconds, one level at a time.  A channel with
% no valid estimate is at level 0.  sel.code = lv + nL*lr indexes the rows
% of env.vCapFam (see envCap).
nL = size(env.etaMin, 2);
if nargin < 3
    sel = struct('lv', [0; 0], 'upTime', [0; 0], 'code', 0, 'outside', false);
    return;
end
e = cfg.est; margin = e.slope(:) * e.dDetect;
sel.outside = false;
for c = 1:2
    cand = 0;
    if est.valid(c)
        lcb = est.lcb(c) - margin(c);
        cand = max(0, sum(lcb >= env.etaMin(c, :)) - 1);
        sel.outside = sel.outside || lcb < env.etaMin(c, 1) - 2*e.eps;   % below the identified family
    end
    if cand < sel.lv(c)
        sel.lv(c) = cand; sel.upTime(c) = 0;
    elseif cand > sel.lv(c)
        sel.upTime(c) = sel.upTime(c) + cfg.Tmpc;
        if sel.upTime(c) >= e.tUp - 1e-9
            sel.lv(c) = sel.lv(c) + 1; sel.upTime(c) = 0;
        end
    else
        sel.upTime(c) = 0;
    end
end
sel.code = sel.lv(1) + nL * sel.lv(2);
end
