function val = interpGrid(vg, kg, T, v, k)
%INTERPGRID Clamped bilinear interpolation of table T(iv,ik) at (v,k).
%   v and k may be arrays of equal size; queries outside the grid are
%   clamped to the boundary (no extrapolation).
v = min(max(v, vg(1)), vg(end));
k = min(max(k, kg(1)), kg(end));
nv = numel(vg); nk = numel(kg);
iv = ones(size(v)); ik = ones(size(k));
for a = 2:nv-1, iv = iv + (v >= vg(a)); end
for a = 2:nk-1, ik = ik + (k >= kg(a)); end
tv = (v - reshape(vg(iv), size(v))) ./ reshape(vg(iv+1) - vg(iv), size(v));
tk = (k - reshape(kg(ik), size(k))) ./ reshape(kg(ik+1) - kg(ik), size(k));
i00 = iv + (ik-1)*nv; i10 = i00 + 1; i01 = i00 + nv; i11 = i01 + 1;
val = (1-tv).*(1-tk).*T(i00) + tv.*(1-tk).*T(i10) + (1-tv).*tk.*T(i01) + tv.*tk.*T(i11);
end
