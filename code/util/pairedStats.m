function st = pairedStats(R, a, b, field)
%PAIREDSTATS Paired comparison of controller b against controller a over all
% draws and maneuvers of a benchmark result R (expBenchmark): number of
% pairs, share of pairs in which b is lower, median difference b - a, and
% the p-value of a two-sided Wilcoxon signed-rank test.
f = strcmp(R.fields, field);
xa = reshape(R.M(:, :, strcmp(R.names, a), f), [], 1);
xb = reshape(R.M(:, :, strcmp(R.names, b), f), [], 1);
d = xb - xa;
st.n = numel(d); st.fracLower = mean(d < 0); st.medianDiff = median(d);
st.p = signedRankP(d);
end

function p = signedRankP(d)
% two-sided Wilcoxon signed-rank test, normal approximation with tie correction
d = d(d ~= 0); n = numel(d);
if n < 10, p = NaN; return; end
r = tiedrank(abs(d));
W = sum(r(d > 0));
mu = n*(n+1)/4;
[~, ~, g] = unique(abs(d)); t = accumarray(g, 1);
sig = sqrt(n*(n+1)*(2*n+1)/24 - sum(t.^3 - t)/48);
z = (W - mu - 0.5*sign(W - mu)) / sig;
p = erfc(abs(z) / sqrt(2));
end

function r = tiedrank(x)
% average ranks for ties (no toolbox dependency)
[xs, o] = sort(x); n = numel(x); r = zeros(n, 1); i = 1;
while i <= n
    j = i;
    while j < n && xs(j+1) == xs(i), j = j + 1; end
    r(o(i:j)) = (i + j) / 2; i = j + 1;
end
end
