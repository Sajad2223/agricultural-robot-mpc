function Voronoi(N,VD,color)
global points;
for i=1:N
    hold on;
    x=points(i,1);
    y=points(i,2);
    str=num2str(i);
    textColor = 'black';
    textBackground = 'black';
     centers = [double(x)-5 double(y)+2];
    radii = 19;
    filledCircle(centers,radii,color(VD(i).indx,:))   
    text(double(x-18),double(y+2),str,'FontSize',10,'Color',textColor);
    filledCircle(centers,radii,color(VD(i).indx,:)) 
    if i==461
    filledCircle(centers,radii,color(VD(462).indx,:))    
    end
    if i==20
    filledCircle(centers,radii,color(VD(17).indx,:))  
    end
    text(double(x-18),double(y+2),str,'FontSize',10,'Color',textColor);
end
end
