function out = SDRE_Cont(MoveHistory,M,color,mh,iter,VD, mode)
global points;
figure(mh);
if mode==1
    temp = iter-2;
else
    temp = iter;
end
for j=1:temp
 for i=1:M

     hold on;
     x=double(points(MoveHistory(j,i),1));
     y=double(points(MoveHistory(j,i),2));
     xf=double(points(MoveHistory(j+1,i),1));
     yf=double(points(MoveHistory(j+1,i),2));

    % plot(linspace(x,xf,100),linspace(y,yf,100),'color',color(i,:),'LineWidth',2)

     end
end

% Add "Start" and "End" annotations for the entire move history
% Start point
if mode==1
    for i=1:M
        startX = double(points(MoveHistory(1, i), 1));
        startY = double(points(MoveHistory(1, i), 2));
        
        plot(startX, startY, 'o', 'MarkerSize', 10, 'MarkerFaceColor', color(i,:), 'Color', color(i,:)); % Start point marker

        x=double(points(MoveHistory(iter, i),1));
        y=double(points(MoveHistory(iter, i),2));
        xf=double(points(MoveHistory(iter, i),1));
        yf=double(points(MoveHistory(iter, i),2));

        out{i} = plot(linspace(x,xf,100),linspace(y,yf,100),'color',color(i,:),'LineWidth',2)

        % End point
        endX = double(points(MoveHistory(iter-1, i), 1));
        endY = double(points(MoveHistory(iter-1, i), 2));
        
        plot(endX, endY, 'o', 'MarkerSize', 10, 'MarkerFaceColor', color(i,:), 'Color', color(i,:)); % End point marker

        text(startX, startY, 'Start', 'FontSize', 12, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'BackgroundColor',color(i,:));
        text(endX, endY, 'End', 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom', 'BackgroundColor',color(i,:));
    end
end


end