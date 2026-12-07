% clc, clear all, close all
x=10;y=10;theta(1)=1;
xf=250;yf=250;
Kv=3;Kw=6;
Edx=x-xf;Edy=y-yf;
tf = 5;
delta = 0.01;
t = [0:delta:tf];
% ex=[0];ey=[0];v=[0];w=[0];
ex=[];ey=[];v=[];w=[];
% ex(1)=cos(theta(i))*Edx+sin(theta(i))*Edy;
% ey(1)=cos(theta(i))*Edy-sin(theta(i))*Edx;
%   v(1)=-Kv*ex(i);
%   w(1)=Kw*atan(ey(i)/ex(i));
%% nonlinear
for i = 1:tf/delta
%     c2 = 0.5; c3 = 1; s = 0.33;
%     A = [-r2*(1+b2*x1(i))      -c4*(x1(i)+1/b2)                            0      -a3*(x1(i)+1/b2);...
%          -c3*x2(i)      r1*(1-b1*x2(i))-(c2*s/d1+c3/b2)                -c2*x2(i)   -a2*x2(i);...
%              0      -x4(i)-c1*(x3(i)+s/d1)+ro*(x3(i)+s/d1)/(alpha+x2(i))  -d1    x2(i)-a1*(x3(i)+s/d1);...
%              0                            0                                0        -d2];
%     B = [0 0 0 1]';
%     [K,S,e] = lqr(A,B,Q,R);
%     x(:,i) = [x1(i) x2(i) x3(i) x4(i)]';
%     U(i) = -K*(x(:,i));
%     x1(i+1) = x1(i)+delta*(-r2*x1(i)*(1+b2*x1(i))-c4*x2(i)/b2-a3*x4(i)/b2-c4*x1(i)*x2(i)-a3*x1(i)*x4(i));
%     x2(i+1) = x2(i)+delta*(r1*x2(i)*(1-b1*x2(i))-(c3/b2+c2*s/d1)*x2(i)-c3*x1(i)*x2(i)-c2*x2(i)*x3(i)-a2*x2(i)*x4(i));
%     x3(i+1) = x3(i)+delta*(-d1*x3(i)-c1*s/d1*x2(i)-a1*s/d1*x4(i)+ro*s/d1*x2(i)/(alpha+x2(i))+ro*x2(i)*x3(i)/(alpha+x2(i))-c1*x2(i)*x3(i)-a1*x3(i)*x4(i));
%     x4(i+1) = x4(i)+delta*(-d2*x4(i)+U(i));
    
    
% ex=cos(x3)*Edx+sin(x3)*Edy;ey=cos(x3)*Edy-sin(x3)*Edx;
  Edx(i)=x(i)-xf;Edy(i)=y(i)-yf; 
ex(i)=cos(theta(i))*Edx(i)+sin(theta(i))*Edy(i);
ey(i)=cos(theta(i))*Edy(i)-sin(theta(i))*Edx(i);
  v(i)=-Kv*ex(i);
  w(i)=Kw*atan(ey(i)/ex(i));
%   v=-Kv*(cos(x3)*Edx+sin(x3)*Edy);w=Kw*atan((cos(x3)*Edy-sin(x3)*Edx)/(cos(x3)*Edx+sin(x3)*Edy));
%   xdot=[v*cos(x3);v*sin(x3);w];
%     v=-Kv*(cos(x3)*Edx+sin(x3)*Edy);w=Kw*atan((cos(x3)*Edy-sin(x3)*Edx)/(cos(x3)*Edx+sin(x3)*Edy));
%   xdot=[ex*cos(x3);ex*sin(x3);w];
 theta(i+1) = theta(i)+delta*w(i);
 
 x(i+1) = x(i)+delta*(v(i)*cos(theta(i)));
  y(i+1) = y(i)+delta*(v(i)*sin(theta(i)));
end
% figure
% plot(t,x)
hold on
% plot(t,y,'g')
% plot(t,theta,'r')
% legend('x_1','x_2','x_3')
% figure
plot(x,y)