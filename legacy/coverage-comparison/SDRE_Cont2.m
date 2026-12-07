function out = SDRE_Cont2(MoveHistory,M,color,mh,iter)
    global points;
    figure(mh);
    x=double(points(MoveHistory(1,1),1))+0.01;
    y=double(points(MoveHistory(1,1),2));
    xf=double(points(MoveHistory(1,2),1));
    yf=double(points(MoveHistory(1,2),2));
    
    hold on
     out = plot(linspace(x,xf,100),linspace(y,yf,100),'color',color,'LineWidth',6)

end