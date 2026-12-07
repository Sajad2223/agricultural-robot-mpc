function filledCircle(centers,radiii,collor)
r = radiii;
%// center
c=centers;
%// number of points
n = 1000;
%// running variable
t = linspace(0,2*pi,n);

x = c(1) + r*sin(t);
y = c(2) + r*cos(t);

%// draw filled polygon
fill(x,y,[1,1,1],'FaceColor',collor,'EdgeColor','none')
%axis equal