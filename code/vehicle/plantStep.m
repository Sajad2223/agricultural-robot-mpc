function X = plantStep(X, uAct, g, P, dt)
%PLANTSTEP One explicit midpoint (RK2) step of the validation plant with a
% zero-order hold on the actuator command.
k1 = plantRhs(X, uAct, g, P);
k2 = plantRhs(X + 0.5*dt*k1, uAct, g, P);
X = X + dt*k2;
X(3,:) = atan2(sin(X(3,:)), cos(X(3,:)));
end
