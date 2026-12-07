function out = SDRE_Cont3(MoveHistory,M,color,mh,iter,VD, mode)
global points;
figure(mh);

for i=1:M
 for j=1:iter
    if(j> length(MoveHistory{i})-1)
        j = length(MoveHistory{i})-1;
    end
     hold on;
     x=double(points(MoveHistory{i}(j),1));
     y=double(points(MoveHistory{i}(j),2));
     xf=double(points(MoveHistory{i}(j+1),1));
     yf=double(points(MoveHistory{i}(j+1),2));

    plot(linspace(x,xf,100),linspace(y,yf,100),'color',color,'LineWidth',2)

 end
end

% Add "Start" and "End" annotations for the entire move history
% Start point
if mode
    for i=1:M
        startX = double(points(MoveHistory{i}(1), 1));
        startY = double(points(MoveHistory{i}(1), 2));
        
        plot(startX, startY, 'o', 'MarkerSize', 8, 'MarkerFaceColor', color, 'Color', color); % Start point marker
        
        out = plot(linspace(x,xf,100),linspace(y,yf,100),'color',color,'LineWidth',2)

        % End point
        endX = double(points(MoveHistory{i}(length(MoveHistory{i})), 1));
        endY = double(points(MoveHistory{i}(length(MoveHistory{i})), 2));
        
        plot(endX, endY, 'o', 'MarkerSize', 8, 'MarkerFaceColor', color, 'Color', color); % End point marker

        text(startX, startY, 'Start', 'FontSize', 12, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', 'BackgroundColor',color);
        text(endX, endY, 'End', 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom', 'BackgroundColor',color);
    end
end
end