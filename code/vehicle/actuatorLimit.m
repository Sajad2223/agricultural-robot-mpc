function [u, sat, rl] = actuatorLimit(uReq, uPrev, plant, dt)
%ACTUATORLIMIT Rate limit then saturate actuator commands (columnwise).
%   sat / rl are logical rows flagging magnitude saturation / rate limiting.
du = uReq - uPrev;
duMax = plant.uRate * dt;
duC = min(max(du, -duMax), duMax);
rl = any(abs(duC - du) > 1e-12, 1);
u = uPrev + duC;
uC = min(max(u, plant.uMin), plant.uMax);
sat = any(abs(uC - u) > 1e-12, 1);
u = uC;
end
