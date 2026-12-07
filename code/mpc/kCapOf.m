function kCap = kCapOf(env, vCap)
%KCAPOF Largest curvature admissible at each speed env.vq for a cap vCap
% over env.kq that does not increase with curvature (0 where none is).
kCap = zeros(size(env.vq));
for a = 1:numel(env.vq)
    idx = find(vCap >= env.vq(a) - 1e-12, 1, 'last');
    if ~isempty(idx), kCap(a) = env.kq(idx); end
end
end
