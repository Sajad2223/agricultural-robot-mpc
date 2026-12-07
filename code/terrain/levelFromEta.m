function lv = levelFromEta(etaMin, eta)
%LEVELFROMETA Envelope-family levels of gain ratios eta (2-by-n).
%   lv(c, i) is the largest level whose threshold etaMin(c, lv+1) is met by
%   channel c (1 traction, 2 turning).  Level 0 is returned when even the
%   level-1 threshold is not met, including for vehicles outside the
%   family.  The row of an envelope family is lv(1,:) + nL*lv(2,:).
lv = zeros(2, size(eta, 2));
for c = 1:2
    lv(c, :) = max(0, sum(eta(c, :) >= etaMin(c, :).', 1) - 1);
end
end
