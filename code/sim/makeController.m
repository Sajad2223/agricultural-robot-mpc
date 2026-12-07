function ctrl = makeController(cfg, name, map, tauS)
%MAKECONTROLLER Controller variants compared in the paper.  All MPC
% variants share the same formulation, weights and solver; they differ
% only in the speed-curvature envelope handed to the controller.
%   'pp'        pure pursuit, static envelope
%   'mpc'       nominal MPC, static envelope (vMax, rMax)
%   'mpc_mu'    proposed margin-aware MPC, certified envelope (M >= threshold)
%   'mpc_fx'    MPC with the worst-case static actuator-authority limit (formula baseline)
%   'mpc_or'    MPC with the envelope family and the true soil level (oracle upper bound)
%   'mpc_ad'    proposed: envelope family, level selected online from the gain estimator
%   'mpc_fxad'  static-formula family with the same online selection (baseline)
%   'mpc_adTXXX'   as 'mpc_ad' with margin threshold XXX/100 for every level (trade-off study)
%   'mpc_fxadSXXX' as 'mpc_fxad' with every speed cap scaled by XXX/100 (trade-off study)
%   'mpc_sXX'   nominal MPC with static limits scaled by XX % (uniform tightening)
%   'mpc_mXXX'  margin-aware MPC with threshold XXX/100 (threshold sweep)
% Ablation (which use of the certified envelope matters):
%   'mpc_P'     certified envelope in the speed profile only
%   'mpc_QJ'    certified envelope in the QP and the projection, static profile
%   'mpc_PQ'    certified envelope in the profile and the QP, no certified projection
% Every controller carries three envelopes: envProfile (desired speed
% profile), env (QP constraint) and envProject (final projection).
ctrl.name = name; ctrl.mp = mpcSetup(cfg, tauS); ctrl.type = 'mpc';
if strcmp(name, 'pp')
    ctrl.type = 'pp'; ctrl.env = staticEnvelope(cfg, 1);
elseif strcmp(name, 'mpc')
    ctrl.env = staticEnvelope(cfg, 1);
elseif strcmp(name, 'mpc_mu')
    ctrl.env = buildEnvelope(cfg, map, map.threshold);
elseif strcmp(name, 'mpc_fx')
    ctrl.env = staticAuthorityEnvelope(cfg);
elseif strcmp(name, 'mpc_or')
    assert(isfield(map, 'fam'), 'mpc_or needs map.fam (see buildEnvelopeFamily).');
    ctrl.env = map.fam; ctrl.oracle = true;
elseif startsWith(name, 'mpc_adT')
    t = str2double(name(8:end)) / 100;
    ctrl.env = familyCaps(cfg, map.fam, t, t); ctrl.adaptive = true;
elseif startsWith(name, 'mpc_fxadS')
    ctrl.env = staticAuthorityFamily(cfg, str2double(name(10:end)) / 100); ctrl.adaptive = true;
elseif strcmp(name, 'mpc_ad')
    assert(isfield(map, 'fam'), 'mpc_ad needs map.fam (see buildEnvelopeFamily).');
    ctrl.env = map.fam; ctrl.adaptive = true;
elseif strcmp(name, 'mpc_fxad')
    ctrl.env = staticAuthorityFamily(cfg); ctrl.adaptive = true;
elseif startsWith(name, 'mpc_s')
    ctrl.env = staticEnvelope(cfg, str2double(name(6:end)) / 100);
elseif startsWith(name, 'mpc_m')
    ctrl.env = buildEnvelope(cfg, map, str2double(name(6:end)) / 100);
elseif any(strcmp(name, {'mpc_P', 'mpc_QJ', 'mpc_PQ'}))
    cert = buildEnvelope(cfg, map, map.threshold); stat = staticEnvelope(cfg, 1);
    use = @(flag) pick(flag, cert, stat);
    ctrl.envProfile = use(any(name(5:end) == 'P'));
    ctrl.env = use(any(name(5:end) == 'Q'));
    ctrl.envProject = use(any(name(5:end) == 'J'));
else
    error('Unknown controller "%s".', name);
end
if ~isfield(ctrl, 'envProfile'), ctrl.envProfile = ctrl.env; end
if ~isfield(ctrl, 'envProject'), ctrl.envProject = ctrl.env; end
end

function e = pick(flag, a, b)
if flag, e = a; else, e = b; end
end
