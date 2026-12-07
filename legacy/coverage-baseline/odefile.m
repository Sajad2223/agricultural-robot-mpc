function xdot=odefile(t,x)
global Kv
global Kw
global Edx
global Edy
x1=x(1);
x2=x(2);
x3=x(3);
%  ex=cos(x3)*Edx+sin(x3)*Edy;ey=cos(x3)*Edy-sin(x3)*Edx;
%   v=-Kv*ex;w=Kw*atan(ey/ex);
%    ex=;ey=;
%   v=-Kv*(cos(x3)*Edx+sin(x3)*Edy);w=Kw*atan((cos(x3)*Edy-sin(x3)*Edx)/(cos(x3)*Edx+sin(x3)*Edy));
%   xdot=[v*cos(x3);v*sin(x3);w];
%     v=-Kv*(cos(x3)*Edx+sin(x3)*Edy);w=Kw*atan((cos(x3)*Edy-sin(x3)*Edx)/(cos(x3)*Edx+sin(x3)*Edy));
  xdot=[-Kv*(cos(x3)*Edx+sin(x3)*Edy)*cos(x3);-Kv*(cos(x3)*Edx+sin(x3)*Edy)*sin(x3);Kw*atan((cos(x3)*Edy-sin(x3)*Edx)/(cos(x3)*Edx+sin(x3)*Edy))];
%   xdot=[x(1)+x(2)];
