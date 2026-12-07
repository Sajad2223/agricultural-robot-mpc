function a = wrapPi(a)
%WRAPPI Wrap angle(s) to (-pi, pi].
a = atan2(sin(a), cos(a));
end
