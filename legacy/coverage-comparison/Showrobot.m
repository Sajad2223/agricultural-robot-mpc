function Showrobot(RobotPos,M,color,mh)
global points;
figure(mh);
for i=1:M
     hold on;
     x1=points(RobotPos(i),1);
     y1=points(RobotPos(i),2);
     plot(x1,y1,'color',color(i,:),'MarkerSize',10,'LineWidth',3); 
     str='R ';
     str=strcat(str,num2str(i));
%      text(double(x+15),double(y+60),str,'FontSize',10,'BackgroundColor',[.7 .9 .7]);
     text(double(x1+15),double(y1+20),str,'FontSize',13,'BackgroundColor',[.7 .9 .7]);
     end