function [Kp, Ki, kff] = bankGains(bank, v, k)
%BANKGAINS Scheduled servo gains: clamped bilinear interpolation of the PI
% bank at speed(s) v and curvature(s) k.  Outputs are 2-by-n.
n = numel(v);
Kp = zeros(2, n); Ki = Kp; kff = Kp;
for c = 1:2
    Kp(c,:) = interpGrid(bank.speedGrid, bank.curvGrid, squeeze(bank.Kp(c,:,:)), v(:).', k(:).');
    Ki(c,:) = interpGrid(bank.speedGrid, bank.curvGrid, squeeze(bank.Ki(c,:,:)), v(:).', k(:).');
    kff(c,:) = interpGrid(bank.speedGrid, bank.curvGrid, squeeze(bank.kff(c,:,:)), v(:).', k(:).');
end
end
