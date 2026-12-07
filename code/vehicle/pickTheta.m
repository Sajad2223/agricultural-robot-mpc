function Pk = pickTheta(P, k)
%PICKTHETA Extract sample(s) k from a parameter struct of rows.
f = fieldnames(P);
for i = 1:numel(f), Pk.(f{i}) = P.(f{i})(:, k); end
end
