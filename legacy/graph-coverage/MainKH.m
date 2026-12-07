clc;clear all;close all;
global Density map row col DG points;
outputDir = '/Users/sajadahmadi/Library/CloudStorage/OneDrive-ClemsonUniversity/Documents/Multi_Agent/figures';  % Specify the directory
% outputDir = 'C:\Users\sahmadi\OneDrive - Clemson University\Documents\Multi_Agent\figures';  % Specify the directory
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%% Initialization
%%%Parameters
numRobot=2; % Number of robots
iter=1;
StopCnt=1;
HtotalOld=1000000;
HtotalNew=0;
deltah=.5;
%%% Voronoi colors
Robot_color(1,:)= [1 0 0]; % Bright Red
Robot_color(2,:)= [0 1 0]; % Bright Green
Robot_color(3,:)= [0 0 1]; % Bright Blue
Robot_color(4,:)= [1 0.647 0]; % Orange

% Obstacle colors
obstacle_color(1,:) = [1 1 0]; % Yellow
% obstacle_color(2,:) = [0.5 0 0.5]; % Purple
% obstacle_color(3,:) = [0 1 1]; % Cyan
% obstacle_color(4,:) = [1 0.078 0.576]; % Pink

% Muddy adrea color
% muddy_light = [0.545 0.271 0.075];  % Saddle Brown (less muddy)
% muddy_dark = [0.412 0.165 0.039];   % Dark Brown (muddier)
muddy_light = [0.647, 0.322, 0.176];  % Dry Mud
muddy_dark = [0.325, 0.204, 0.137];   % Wet Mud

muddy_gradient = [linspace(muddy_light(1), muddy_dark(1), 100)', ...
                  linspace(muddy_light(2), muddy_dark(2), 100)', ...
                  linspace(muddy_light(3), muddy_dark(3), 100)'];

%%% == Function

n = 480; % Number of nodes

% Specify the indices and their corresponding values
P_rob=[22 39 362 459];  % Robot Initial Positions
specifiedIndices = [88, 73, 446, 373];
specifiedValues = [1000, 1000, 1000, 1000];

% Initialize the array with zeros
Density = zeros(1, n);

% Assign values to the specified indices
% Density(specifiedIndices) = specifiedValues;
Density2 = zeros(1,n);
Density2(specifiedIndices) = specifiedValues;

% Initialization
Density = zeros(size(Density2)); % Initialize Density with zeros
nonzero_values = cell(1, numRobot); % Store nonzero values for each robot
nonzero_indices = cell(1, numRobot); % Store indices of nonzero values for each robot
current_index = ones(1, numRobot); % Track the current nonzero value for each robot
    
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%% Map and Graph
inputfile='Big_ARG.jpg';
load('AGR14.mat');

PDG=digraph(DG);plot(PDG)
rows = 20;
cols = 24;
PDG = Graph_maker(rows,cols, 0.2);
plot(PDG)
DG = adjacency(PDG);
N = size(DG,1);
OrgMat = full(DG);

%%%
img= imread(inputfile); 
map=img;
% read points of the graph nodes 
fid = fopen('point2.txt');
C = textscan(fid,'%d %d');
ptempx=C{1,1};
ptempy=C{1,2};
points=[ptempx,ptempy];

% Obstacle path
weights = ones(numedges(PDG), 1); % Default weights

% Ploting graph edges with direction
figure;
imshow(map);
hold on
p = plot(PDG, 'XData', points(:,1), 'YData', points(:,2), ...
          'ArrowSize', 8);
% Define obstacle moves
obstacle_moves = [];
obstacle_moves = {
    [30, 29, 28, 27, 26, 6 ]; % Obstacle 1
    [33, 13, 14, 15, 35, 55, 75]; % Obstacle 2
    [388, 387, 386, 385, 384, 364, 344, 324]; % Obstacle 3
    [374, 375, 376, 377, 357, 337] %Obstacle 4
};

numObstacles = length(obstacle_moves);
highWeight = 1000; % Weight for the edge with the obstacle
decayFactor = 10; % Factor for reducing weights for future edges
N_obstacle = 3; % Number of future edges to update

% Initialize variables for each obstacle
obstacle_edge_numbers = ones(size(obstacle_moves)); % Tracks current edge for each obstacle

%%%%%%%%%%%%%%%%% Soil condition
Muddy_mode = 0;
mh3=figure(3);
imshow(map);

 mh=figure;
imshow(map);

Soil = [25, 26;
        15, 16;
        35, 36;
        55, 56;
        65, 66;
        384, 385;
        378, 377];
Soil_weight = [100, 10e20, 100, 100, 70, 50, 70];
% Soil_weight = [100, 100, 60, 70];
weight_norm = (Soil_weight - min(Soil_weight)) / (max(Soil_weight) - min(Soil_weight)) * 99 + 1;     % Normalize Soil_weight to the range [1, 100]
if Muddy_mode
    for p = 1:length(Soil_weight)
        currentEdge = Soil(p, :);
        edgeIndex = find(PDG.Edges.EndNodes(:,1) == currentEdge(1) & ...
                                 PDG.Edges.EndNodes(:,2) == currentEdge(2));
        if isempty(edgeIndex)
            edgeIndex = find(PDG.Edges.EndNodes(:,1) == currentEdge(2) & ...
            PDG.Edges.EndNodes(:,2) == currentEdge(1));
        end
        weights(edgeIndex) = Soil_weight(p);

         % Determine color based on weight
        gradient_index = round(weight_norm(p)); % Map weight to gradient index
        edge_color = muddy_gradient(gradient_index, :); % Get corresponding color
        SDRE_Cont2(Soil(p,:),1,edge_color,mh3,1);
        SDRE_Cont2(Soil(p,:),1,edge_color,mh,1);
    end
end

Default_weight = weights;
PDG.Edges.Weight = Default_weight;
DG = adjacency(PDG, 'weighted');
N = size(DG,1);
OrgMat = full(DG);

%%%%%%%%%%%%%%%%%%%%%%%%%%%% Main Algorithm
Hiter=[];
mh2=figure(2);
imshow(map);
RobotPos=P_rob;
MoveHistory=RobotPos;

Rob_Cost = [];
while(iter<100)
    
    % Reset weights to default
    weights(:) = Default_weight; % Reset weights
    if(~isempty(obstacle_moves) && iter>3)
        % Loop through each obstacle move
        for obsIdx = 1:length(obstacle_moves)
            obstacle_move = obstacle_moves{obsIdx};
            if ~isempty(obstacle_move)
                % Calculate obstaclePath for this obstacle
                obstaclePath = [obstacle_move(1:end-1)', obstacle_move(2:end)'];
                
                if obstacle_edge_numbers(obsIdx) > size(obstaclePath, 1)
                    obstacle_edge_numbers(obsIdx) = size(obstaclePath, 1);
                    continue; % Skip if we've processed all edges for this obstacle
                end
                
                % Get the current edge
                currentEdge = obstaclePath(obstacle_edge_numbers(obsIdx), :);
                edgeIndex = find(PDG.Edges.EndNodes(:, 1) == currentEdge(1) & ...
                PDG.Edges.EndNodes(:, 2) == currentEdge(2));
                if isempty(edgeIndex)
                    edgeIndex = find(PDG.Edges.EndNodes(:, 2) == currentEdge(1) & ...
                    PDG.Edges.EndNodes(:, 1) == currentEdge(2));
                end
                if ~isempty(edgeIndex)
                    weights(edgeIndex) = highWeight;
                end
                
                % Update future edges
                for n = 1:N_obstacle
                    nextEdgeIdx = obstacle_edge_numbers(obsIdx) + n;
                    if nextEdgeIdx <= size(obstaclePath, 1)
                        nextEdge = obstaclePath(nextEdgeIdx, :);
                        edgeIndex = find(PDG.Edges.EndNodes(:, 1) == nextEdge(1) & ...
                        PDG.Edges.EndNodes(:, 2) == nextEdge(2));
                        if isempty(edgeIndex)
                            edgeIndex = find(PDG.Edges.EndNodes(:, 1) == nextEdge(2) & ...
                            PDG.Edges.EndNodes(:, 2) == nextEdge(1));
                        end
                        if ~isempty(edgeIndex)
                            weights(edgeIndex) = highWeight / (decayFactor^n);
                            if edgeIndex + 20 < 481, weights(edgeIndex + 20) = highWeight; end
                            if edgeIndex - 20 > 0, weights(edgeIndex - 20) = highWeight; end
                            if edgeIndex + 1 < 481, weights(edgeIndex + 1) = highWeight; end
                            if edgeIndex - 1 > 0, weights(edgeIndex - 1) = highWeight; end
                        end
                    end
                end
            
            % Increment the edge number for this obstacle
            obstacle_edge_numbers(obsIdx) = obstacle_edge_numbers(obsIdx) + 1;
            end
        end
        
        % Update the graph with new weights
        PDG.Edges.Weight = weights;
        DG = adjacency(PDG, 'weighted');
        N = size(DG, 1);
        OrgMat = full(DG);
    end
    iter
    finishflag=1;
    if (abs(HtotalNew-HtotalOld)>deltah)
        HtotalOld=HtotalNew;
        finishflag=0;
    end
    if (finishflag==1)
        break;
    end
    if (iter<2)
        NextRobotPos=RobotPos;
    else
        RobotPos=NextRobotPos;
    end
    Showrobot(RobotPos,numRobot,Robot_color,mh2);
    
    %%%compute Voronoi 
    for k=1:numRobot
        indx1=RobotPos(k);
        [dist,path] = graphshortestpath(DG,indx1);
        % [dist,path,pred] = graphshortestpath(DG,indx1);
        Dist(k,:)=dist;
        Path(k).p=path;
    end
    len=size(Dist,2);
    
    % In the follwoing for loop, it choose a node, find the distance of all
    % robot to that node, find the minimum distance, attach the node to the
    % robot in the Voronoi
    for i=1:len
    temp=[];
    temp=Dist(:,i); % Gives the distance of node to each robot
    [val indx]=min(temp); % Find the minmum distance, which robot is closer, how much distance between the node
    VOR(i).indx=indx;
    VOR(i).cost=val;
    % VOR(i).coords = i;
    end
    Voronoi(N,VOR,Robot_color);
    % Compute cost for each robot
    
    indx_values = [VOR.indx]; % Extract indices from VOR
    for robot_index = 1:numRobot
        % Find nodes assigned to the current robot
        robot_nodes = find(indx_values == robot_index);
        robot_density = Density2(robot_nodes);
        
        % Store nonzero values and their indices
        nonzero_indices{robot_index} = robot_nodes(robot_density > 0);
        nonzero_values{robot_index} = robot_density(robot_density > 0);
        
        % Sort nonzero values in descending order and adjust indices accordingly
        [sorted_values, sort_order] = sort(nonzero_values{robot_index}, 'descend');
        nonzero_values{robot_index} = sorted_values;
        nonzero_indices{robot_index} = nonzero_indices{robot_index}(sort_order);
        % Assign the first nonzero value to Density
        if ~isempty(nonzero_values{robot_index}) && iter==1
            Density(nonzero_indices{robot_index}(1)) = nonzero_values{robot_index}(1);
        end
    end
    
    HRob = zeros(1, numRobot); % Reset HRob for each iteration
    for k = 1:numRobot
        robindx = RobotPos(k); % Get robot position
        HRob(k) = Cost(robindx, VOR, robindx, k); % Compute the cost for the robot
        
        % Check if HRob is zero and if more nonzero values are available
        if HRob(k) == 0 && current_index(k) < numel(nonzero_values{k})
            % Move to the next nonzero value
            current_index(k) = current_index(k) + 1;
            
            % Update Density: set the previous value to zero
            if current_index(k) > 1
                prev_index = nonzero_indices{k}(current_index(k) - 1);
                Density(prev_index) = 0;
            end
            
            % Set the next nonzero value
            next_index = nonzero_indices{k}(current_index(k));
            next_value = nonzero_values{k}(current_index(k));
            Density(next_index) = next_value;
        end
    end
    HRob(k) = Cost(robindx, VOR, robindx, k); % Compute the cost for the robot
    % %compute cost for curretn robot
    % indx_values = [VOR.indx];
    % for robot_index=1:numRobot
    %     robot_nodes = find(indx_values == robot_index);
    %     robot_density = Density2(robot_nodes);
    %     nonzero_count = sum(robot_density ~= 0);
    %     nonzero_indx{i} = find(robot_density>0);
    % 
    % end
    % if iter==1
    % 
    % end
    % HRob=[];
    % for k=1:numRobot
    %     robindx=RobotPos(k);
    %     HRob(k)=Cost(robindx,VOR,robindx,k);
    % end
    Rob_Cost = [Rob_Cost;HRob];
    
    
    %compute cost for robots' neighbors 
    Hngbr=[];
    for k=1:numRobot
        robindx=RobotPos(k);
        % comppute the first vectore
        [val indx1]=find(OrgMat(robindx,:)>0);
        cnt=1;
    for p=1:size(indx1,2)
        nebr=indx1(p);
        Hngbr(k).h(p)=Cost(nebr,VOR,robindx,k);
    end
    end
    % find the neighbor which is best next pos
    for k=1:numRobot
        robindx=RobotPos(k);
        temph=Hngbr(k).h;
        [val indx]=min(temph);
        [valngbr indxngbr]=find(OrgMat(robindx,:)>0);
    
        if (val<HRob(k))
            %select next pos for the robot
            NextRobotPos(k)=indxngbr(indx);
        end
    end
    
    HtotalNew=0;
    for k=1:numRobot
        HtotalNew=HtotalNew+HRob(k);
    end
    
    Hiter(iter)=HtotalNew;
    iter=iter+1;
    MoveHistory(iter,:)=NextRobotPos;
    if iter>5
        SDRE_Cont(MoveHistory(end-4:end,:),numRobot,Robot_color,mh3,4,VOR,0);
        % SDRE_Cont(obstacle_move(end-5:end),1,color(4,:),mh3,4,VOR);
    
    else
        SDRE_Cont(MoveHistory,numRobot,Robot_color,mh3,iter,VOR,0);
    
    end
    if ~isempty(obstacle_moves)
        SDRE_Cont3(obstacle_moves,numObstacles,obstacle_color,mh3,iter,VOR, 0);
    end
    % filename = sprintf('%s/step_%d.png', outputDir, iter);
    % saveas(gcf, filename);
end  

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%%%%%%%%%%%%%%%%% Plotting
   
    % Showrobot(RobotPos,numRobot,Robot_color,mh);
    
    out1 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh,iter,VOR,1);
    figure(mh3)
    Voronoi(N,VOR,Robot_color);
    out2 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh3,iter,VOR,1);
    % Showrobot(RobotPos,numRobot,Robot_color,mh2);
    % Voronoi(N,VOR,Robot_color);
    figure(mh)
    lgd = legend([out1{1}, out1{2}, out1{3}, out1{4}], "UGV 1", "UGV 2", "UGV 3", "UGV 4", 'NumColumns', 4, 'Location', 'southeast', 'FontSize', 10)
    lgd.Position = [0.1396    0.0364    0.6604    0.0204];
    figure(mh3)
    lgd2 = legend([out2{1}, out2{2}, out2{3}, out2{4}], "UGV 1", "UGV 2", "UGV 3", "UGV 4", 'NumColumns', 4, 'Location', 'southeast', 'FontSize', 10)
    lgd2.Position = [0.1396    0.0364    0.6604    0.0204];
    if ~isempty(obstacle_moves)
        out = SDRE_Cont3(obstacle_moves,numObstacles,obstacle_color,mh,iter,VOR, 1);
        lgd = legend([out1{1}, out1{2}, out1{3}, out1{4}, out], "UGV 1", "UGV 2", "UGV 3", "UGV 4","Obstacle", 'NumColumns', 4, 'Location', 'southeast', 'FontSize', 10)
        lgd.Position = [0.1396    0.0364    0.6604    0.0204];
    end
    figure
    plot(1:iter-1,Hiter,'g','LineWidth',2);
    grid on;
    xlabel('Iterations');
    ylabel('H');

    figure(mh);
    % Add the color bar
    colormap(muddy_gradient); % Use the gradient as colormap
    cbar = colorbar;          % Add color bar
    caxis([min(Soil_weight), max(Soil_weight)]); % Set limits to min/max Soil_weight
    ylabel(cbar, 'Muddy Weight'); % Label for the color bar


    % Plot the cost functions for all robots
    figure;
    hold on; % To overlay plots
    for i = 1:size(Rob_Cost, 2)
        plot(1:iter-1, Rob_Cost(:, i), 'LineWidth', 1.5, 'color',Robot_color(i,:),'DisplayName', ['UGV ' num2str(i)]);
    end
        
    % Customize the plot
    xlabel('Iteration', 'FontSize', 12);
    ylabel('Cost', 'FontSize', 12);
    % title('Cost Function of Multiple Robots');
    legend('show', 'FontSize', 10); % Display legend with robot labels
    grid on;
    % mh4 = figure;
    % % Agent1 trajectory
    % [e1, e2]=ind2sub([rows,cols],MoveHistory(:,1));
    % % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    % path1 = [e1,e2,(1:iter)'];
    % out1 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, [0 0 1]);
    % 
    % if ~isempty(obstacle_moves)
    %     hold on
    %     SDRE_Cont3(obstacle_moves,numObstacles,obstacle_color,mh3,iter,VOR);
    %     [e1, e2]=ind2sub([rows,cols],obstacle_move1); 
    %     % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    %     path1 = [e1,e2,(1:iter)'];
    %     out2 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, Robot_color(4,:));
    %     legend( [out1, out2],  "Agent Trajectory","Obstacle Trajectory")
    % end
    % 
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
