function sv = servoInit(n)
%SERVOINIT Zero servo state for n parallel loops.
sv = struct('I', zeros(2, n), 'uPrev', zeros(2, n), 'rf', zeros(2, n));
end
