
clc;clear all;

close all;
global Density map row col DG1 DG2 points PDG1 PDG2;
outputDir = '/Users/sajadahmadi/Library/CloudStorage/OneDrive-ClemsonUniversity/Documents/Multi_Agent/figures';  % Specify the directory
% outputDir = 'C:\Users\sahmadi\OneDrive - Clemson University\Documents\Multi_Agent\figures';  % Specify the directory
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%% Initialization
%%%Parameters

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
obstacle_color(1,:) = [1 0.64 0]; % Yellow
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
P_rob=[61 420];  % Robot Initial Positions
numRobot= length(P_rob); % Number of robots
% specifiedIndices = [204, 342, 346, 349, 289,    313, 275, 276, 158, 55, 53, 51];
specifiedIndices = [203  137 342   346   348 , 131, 397,   313 276 275 55 53, 67, 168, 431];
% specifiedIndices = [204, 313];
specifiedIndices1 = [204, 342, 346, 349, 289];
specifiedIndices2 = [313, 275, 276, 158, 55, 53, 51];
specifiedValues = [100, 90, 50,80, 20, 20, 13,    110, 90, 80, 20, 10, 9, 11, 10];
specifiedValues = 100 *ones(size(specifiedIndices));
% specifiedValues = [1000, 1200];
% specifiedIndices = [204, 342,158, 55, 346, 349, 53, 289, 51, 275, 276, 313];
% specifiedValues = 101:(100 + length(specifiedIndices));


% Initialize the array with zeros
Density = zeros(1, n);

% Assign values to the specified indices
% Density(specifiedIndices) = specifiedValues;
Density2 = zeros(1,n);
Density2(specifiedIndices) = specifiedValues;
% Density(specifiedIndices) = specifiedValues;
visited_nodes = []; % Initialize a global array to store visited nodes
% Initialization
% Density = zeros(size(Density2)); % Initialize Density with zeros
nonzero_values = cell(1, numRobot); % Store nonzero values for each robot
nonzero_indices = cell(1, numRobot); % Store indices of nonzero values for each robot
current_index = ones(1, numRobot); % Track the current nonzero value for each robot
    
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%% Map and Graph
inputfile='Big_ARG.jpg';
load('AGR14.mat');

% PDG1=digraph(DG1);
% PDG2=digraph(DG2);
% plot(PDG)
rows = 20;
cols = 24;
% PDG1 = Graph_maker(rows,cols,1);
% PDG2 = Graph_maker(rows,cols,2);
% save('PDG1.mat', 'PDG1');
% save('PDG2.mat', 'PDG2');

load('PDG1.mat', 'PDG1');
load('PDG2.mat', 'PDG2');
N = size(PDG1.Nodes,1);
% PDG2.Edges.Weight = PDG1.Edges.Weight;

% PDG2 = PDG;

DG1 = adjacency(PDG1);
DG2 = adjacency(PDG2);
% N = size(DG1,1);
% OrgMat = full(DG1);


%%%
img= imread(inputfile); 
map=img;
% read points of the graph nodes 
load points2.txt
fid = fopen('points2.txt');
C = textscan(fid,'%d %d');
ptempx=C{1,1};
ptempy=C{1,2};
points=[ptempx,ptempy];

weights1 = PDG1.Edges.Weight; % Weights for Robot 1's graph
weights2 = PDG2.Edges.Weight; % Weights for Robot 2's graph
% Ploting graph edges with direction
figure;
imshow(map);
hold on
% p = plot(PDG, 'XData', points(:,1), 'YData', points(:,2), ...
%           'ArrowSize', 8);
% Define obstacle moves
obstacle_moves = [];
% obstacle_moves = {
%     [467 447 446 445 445 444 443 442 422 402 382 362 342 322 302 282 262]
%     [7 27 47 67 87 107 127 147]
%     [332 331 330, 310, 290, 270 250]
%     [ 292 272 252]
%     [12 32 52 53 54 55 56 57 77]
%     [475 455 435 415 416 417 418 418 418 418 438 458 478]
%     % [207 187 167 147 127 107]
%     % [9 29 49 69 89 109 129 149 169 189]
%     % [9, 29, 49, 69, 89, 109, 129, 149, 169, 189, 209, 229, 249, 269, 289, 309, 329, 349, 369 ]
%     };

% obstacle_moves = {
%     [3 23 43 63 83 103 123 143 163 183 203 223 243 263]
%     [462 442 422 402 382 362 342 322 302 282]
%     [469 449 429 409 389 369 349 329 309 289 269 270 250 230 210 190 191 192 172 152 132 112 92 72 52]
%     [469 449 429 409 389 369 349 329 309 289 269 268 267 247 227 207 187 167 147 127]
%     [15 35 55 75 95]
%     [471 472 473 474 475 455 435 415 395 375 355]
%     };

% obstacle_moves = {
%     % [402, 382, 362, 342, 322, 202]
%     % [348,348,348,348,348,348,348,347, 346, 345, 365, 385, 405, 425, 445, 465]
%     % [ 344, 324, 304, 284, 264, 244, 224, 204, 184, 164, 144, 124, 104, 84, 64, 44, 24]
%     [302, 282, 262, 242, 222, 202, 203, 204, 205]
%     [137, 157, 177, 197, 217, 237, 257, 277, 278, 279, 319, 339, 359, 379, 399, 419, 439, 459, 479]
%     [60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 59, 58, 57, 37, 17, 16]
%     [11, 31, 51, 71, 91, 111, 131,130, 129, 128, 127, 147, 167]
%     };
% obstacle_moves = {
% 
%     [462, 442, 422, 402, 382, 362, 342, 322, 302, 282, 262, 242, 222, 202, 182, 162, 161]; % Obstacle 1
%     [7, 7,7,7,7,7,7, 27, 47, 48, 49, 50, 51, 52, 53, 54, 55, 75, 95, 115, 135, 155, 175, 176, 177, 178, 179, 180]
%     % [8, 28, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60]
%     % [471, 451, 431, 411, 391, 371, 351, 331, 311, 312, 313, 314, 315, 335, 355, 375, 395, 415, 435, 455, 475]
%     [280, 280, 280, 280, 280, 280, 280, 280, 279, 278, 277, 276, 275, 274, 294, 314, 334, 354, 374, 394, 414, 434, 454, 474];% Obstacle 2
%     [469, 469, 469, 469, 469, 449, 429, 409, 389, 369, 349, 348, 347, 346, 345, 344];
%     % [477, 477, 477, 457, 437, 417, 397, 377, 357, 337, 317, 297, 277, 257, 237, 238, 239, 240] % Obstacle 3
%     % [374, 375, 376, 377, 357, 337] %Obstacle 4
% };

numObstacles = length(obstacle_moves);
highWeight = inf; % Weight for the edge with the obstacle
decayFactor = 5; % Factor for reducing weights for future edges
N_obstacle = 3; % Number of future edges to update

% Initialize variables for each obstacle
obstacle_edge_numbers = ones(size(obstacle_moves)); % Tracks current edge for each obstacle

%%%%%%%%%%%%%%%%% Soil condition
Muddy_mode = 0;
mh3=figure(3);
imshow(map);
for i=1:length(specifiedIndices)
    x=double(points(specifiedIndices(i),1));
    y=double(points(specifiedIndices(i),2));
    hold on
    plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
end

mh=figure;
imshow(map);
for i=1:length(specifiedIndices)
    x=double(points(specifiedIndices(i),1));
    y=double(points(specifiedIndices(i),2));
    hold on
    plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
end
Soil = [];


Soil = [
    6, 7;
    6, 26;
    26, 46;
    46, 66;
    264, 265;
    284, 285;
    343, 344;
    344, 345;
    273, 274;
    57, 58;
    58, 59;
    78, 79;
    153, 173;
    202, 222;
    222, 242;
    217, 237;
    237, 257;
    257, 277;
    217, 218;
];

Soil_weight = [100, 80, 70, 50, 150, 120, 60, 70, 90, 110, 80, 70, 40, 50, 70, 60, 50, 90, 130];
weight_norm = (Soil_weight - min(Soil_weight)) / (max(Soil_weight) - min(Soil_weight)) * 99 + 1; % Normalize Soil_weight to the range [1, 100]

% Muddy condition processing
if Muddy_mode
    % Process for Robot 1
    for p = 1:length(Soil_weight)
        currentEdge = Soil(p, :);
        edgeIndex = find(PDG1.Edges.EndNodes(:, 1) == currentEdge(1) & PDG1.Edges.EndNodes(:, 2) == currentEdge(2));
        if isempty(edgeIndex)
            edgeIndex = find(PDG1.Edges.EndNodes(:, 1) == currentEdge(2) & PDG1.Edges.EndNodes(:, 2) == currentEdge(1));
        end
        if ~isempty(edgeIndex)
            PDG1.Edges.Weight(edgeIndex) = PDG1.Edges.Weight(edgeIndex) + Soil_weight(p); % Update weight for Robot 1
        end

        % Determine color based on weight
        gradient_index = round(weight_norm(p)); % Map weight to gradient index
        edge_color = muddy_gradient(gradient_index, :); % Get corresponding color
        SDRE_Cont2(Soil(p, :), 1, edge_color, mh3, 1);
        SDRE_Cont2(Soil(p, :), 1, edge_color, mh, 1);
    end

    % Process for Robot 2 (same as Robot 1, but on PDG2)
    for p = 1:length(Soil_weight)
        currentEdge = Soil(p, :);
        edgeIndex = find(PDG2.Edges.EndNodes(:, 1) == currentEdge(1) & PDG2.Edges.EndNodes(:, 2) == currentEdge(2));
        if isempty(edgeIndex)
            edgeIndex = find(PDG2.Edges.EndNodes(:, 1) == currentEdge(2) & PDG2.Edges.EndNodes(:, 2) == currentEdge(1));
        end
        if ~isempty(edgeIndex)
            PDG2.Edges.Weight(edgeIndex) = PDG2.Edges.Weight(edgeIndex) + Soil_weight(p); % Update weight for Robot 2
        end

        % Determine color based on weight
        gradient_index = round(weight_norm(p)); % Map weight to gradient index
        edge_color = muddy_gradient(gradient_index, :); % Get corresponding color
        SDRE_Cont2(Soil(p, :), 1, edge_color, mh3, 1);
        SDRE_Cont2(Soil(p, :), 1, edge_color, mh, 1);
    end
end


% Update Robot 1's adjacency matrix with new weights
Default_weight1 = PDG1.Edges.Weight; % Ensure the graph has updated weights
DG1 = adjacency(PDG1); % Update adjacency matrix for Robot 1
N1 = size(DG1, 1);
OrgMat1 = full(DG1);

% Update Robot 2's adjacency matrix with new weights
Default_weight2 = PDG2.Edges.Weight; % Ensure the graph has updated weights
DG2 = adjacency(PDG2); % Update adjacency matrix for Robot 2
N2 = size(DG2, 1);
OrgMat2 = full(DG2);


% Soil = [
%         6,7;
%         6, 26;
%         26, 46;
%         46, 66;
%         264, 265;
%         284, 285;
%         343, 344;
%         344,345;
%         273, 274;
%         % 56,57;
%         57,58;
%         58,59;
%         78,79;
%         153, 173
%         202,222;
%         222,242;
%         217, 237;
%         237, 257;
%         257, 277;
%         217, 218;
% 
% ];
% Soil_weight = [100, 80, 70, 50, 150, 120, 60, 70, 90, 110, 80, 70, 40, 50, 70, 60, 50, 90, 130];
% % Soil_weight = [100, 100, 60, 70];
% weight_norm = (Soil_weight - min(Soil_weight)) / (max(Soil_weight) - min(Soil_weight)) * 99 + 1;     % Normalize Soil_weight to the range [1, 100]
% if Muddy_mode
%     for p = 1:length(Soil_weight)
%         currentEdge = Soil(p, :);
%         edgeIndex = find(PDG.Edges.EndNodes(:,1) == currentEdge(1) & ...
%                                  PDG.Edges.EndNodes(:,2) == currentEdge(2));
%         if isempty(edgeIndex)
%             edgeIndex = find(PDG.Edges.EndNodes(:,1) == currentEdge(2) & ...
%             PDG.Edges.EndNodes(:,2) == currentEdge(1));
%         end
%         weights(edgeIndex) = weights(edgeIndex) + Soil_weight(p);
% 
%          % Determine color based on weight
%         gradient_index = round(weight_norm(p)); % Map weight to gradient index
%         edge_color = muddy_gradient(gradient_index, :); % Get corresponding color
%         SDRE_Cont2(Soil(p,:),1,edge_color,mh3,1);
%         SDRE_Cont2(Soil(p,:),1,edge_color,mh,1);
%     end
% end
% 
% Default_weight = weights;
% PDG.Edges.Weight = Default_weight;
% DG = adjacency(PDG, 'weighted');
% N = size(DG,1);
% OrgMat = full(DG);



% bestPath1 = findShortestVisitPath(PDG,P_rob(1), specifiedIndices1)
% bestPath2 = findShortestVisitPath(PDG, P_rob(2), specifiedIndices2)
%%%%%%%%%%%%%%%%%%%%%%%%%%%% Main Algorithm
Hiter=[];
mh2=figure(2);
imshow(map);
RobotPos=P_rob;
MoveHistory=RobotPos;
sudden = 0;
suddens = [5 34 45 30 12 0 ];
Rob_Cost = [];
while(iter<100)
    % Reset weights to default for each robot
    PDG1.Edges.Weight = Default_weight1; % Reset Robot 1's graph
    PDG2.Edges.Weight = Default_weight2; % Reset Robot 2's graph

   


    % Update graph weights for each robot based on environment (e.g., obstacles)
    for robotIdx = 1:numRobot
        if robotIdx == 1
            PDG = PDG1; % Robot 1's PDG
            weights = weights1; % Robot 1's weights
        else
            PDG = PDG2; % Robot 2's PDG
            weights = weights2; % Robot 2's weights
        end

        if(~isempty(obstacle_moves))
            % Loop through each obstacle move
            for obsIdx = 1:length(obstacle_moves)
                if obsIdx==2
                    sudden =12;
                elseif obsIdx==3
                    sudden = 10;
                elseif obsIdx==4
                    sudden = 30;
                elseif obsIdx==5
                    sudden = 15;
                elseif obsIdx==6
                    sudden = 0;
                else
                    sudden =0;
                end
                if iter>sudden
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
                                    weights(edgeIndex) = weights(edgeIndex) + highWeight / (decayFactor^n);
                                    if edgeIndex + 20 < 481, weights(edgeIndex + 20) = weights(edgeIndex + 20) + highWeight; end
                                    if edgeIndex - 20 > 0, weights(edgeIndex - 20) = weights(edgeIndex - 20) + highWeight; end
                                    if edgeIndex + 1 < 481, weights(edgeIndex + 1) = weights(edgeIndex + 1)+ highWeight; end
                                    if edgeIndex - 1 > 0, weights(edgeIndex - 1) = weights(edgeIndex - 1) + highWeight; end
                                end
                            end
                        end

                        % Increment the edge number for this obstacle
                        obstacle_edge_numbers(obsIdx) = obstacle_edge_numbers(obsIdx) + 1;
                    end

                end
            end

            % Update the graph with the modified weights for the current robot
            if robotIdx == 1
                PDG1.Edges.Weight = weights;
                DG1 = adjacency(PDG1); % Update DG1 for Robot 1
            else
                PDG2.Edges.Weight = weights;
                DG2 = adjacency(PDG2); % Update DG2 for Robot 2
            end
        end
    end

        
    %     % Update the graph with new weights
    %     PDG.Edges.Weight = weights;
    %     DG = adjacency(PDG, 'weighted');
    %     N = size(DG, 1);
    %     OrgMat = full(DG);
    % end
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
    
    if iter ==46
        x = 1;
    end
    if iter >6
        x = 2;
        unique(Density)
        x = 3;
    end
    % Process the shortest paths for each robot using its own PDG
    for robotIdx = 1:numRobot
        if robotIdx == 1
            PDG = PDG1; % Robot 1's PDG
        else
            PDG = PDG2; % Robot 2's PDG
        end
        
        [dist, path] = graphshortestpath(PDG, RobotPos(robotIdx), specifiedIndices(robotIdx)); % Shortest path for the robot
        Dist(robotIdx, :) = dist;
        Path(robotIdx).p = path;
    end


    % %%%compute Voronoi 
    % for k=1:numRobot
    %     indx1=RobotPos(k);
    %     [dist,path] = graphshortestpath(DG,indx1,k);
    %     % [dist,path,pred] = graphshortestpath(DG,indx1);
    %     Dist(k,:)=dist;
    %     Path(k).p=path;
    % end
    len=size(Dist,2);
    
    % In the follwoing for loop, it choose a node, find the distance of all
    % robot to that node, find the minimum distance, attach the node to the
    % robot in the Voronoi
    for i=1:len
        temp1=[];
        temp1=Dist(:,i); % Gives the distance of node to each robot
        [val indx]=min(temp1); % Find the minmum distance, which robot is closer, how much distance between the node
        VOR(i).indx=indx;
        VOR(i).cost=val;
        % VOR(i).coords = i;
    end
    % Voronoi(N,VOR,Robot_color);
    temp1 =0;
    for i = 1:480
        if VOR(i).indx ==1
            temp1 = temp1 +1;
        end
    end
    % temp
    % Compute cost for each robot

    indx_values = [VOR.indx]; % Extract indices from VOR
    for robot_index = 1:numRobot
        robindx = RobotPos(robot_index); % Get robot position
        HRob(robot_index) = Cost(robindx, VOR, robindx, robot_index,0); % Compute the cost for the robot

        if HRob(robot_index) == 0
            % Find nodes assigned to the current robot
            robot_nodes = find(indx_values == robot_index);

            robot_density = Density2(robot_nodes);

            % Store nonzero values and their indices
            nonzero_indices{robot_index} = robot_nodes(robot_density > 0);
            nonzero_values{robot_index} = robot_density(robot_density > 0);

            % Sort to chosse the closest robot

            % Compute the Euclidean distance between each nonzero index and the robot position
            robot_position = RobotPos(robot_index); % Assuming RobotPos is a matrix with positions

            distance = distances(PDG, robot_position, nonzero_indices{robot_index}); % Compute distance
            distance(ismember(nonzero_indices{robot_index}, visited_nodes)) = distance(ismember(nonzero_indices{robot_index}, visited_nodes)) + 1e6;
            % Sort based on distance
            [sorted_values, sort_order] = sort(distance); 

            % Reorder the indices and values based on sorted distances
            nonzero_values{robot_index} = nonzero_values{robot_index}(sort_order);
            nonzero_indices{robot_index} = nonzero_indices{robot_index}(sort_order);

            mask = ismember(nonzero_indices{robot_index}, visited_nodes); % Find indices in visited_nodes
            nonzero_values{robot_index}(mask) = nonzero_values{robot_index}(mask) + 1e6; % Add 1e6 to those values
            if all(nonzero_values{robot_index} > 1e6)
                 continue;
            end
            % % Remove visited nodes
            % mask = nonzero_values{robot_index} ~= 1e6; % Logical mask to exclude 1e6 values
            % nonzero_values{robot_index} = nonzero_values{robot_index}(mask);
            % nonzero_indices{robot_index} = nonzero_indices{robot_index}(mask);

            % [sorted_values, sort_order] = sort(nonzero_values{robot_index}, 'ascend'); % Sort values in descending order
            % nonzero_values{robot_index} = nonzero_values{robot_index}(sort_order);
            % nonzero_indices{robot_index} = nonzero_indices{robot_index}(sort_order);
            % Sort nonzero values in descending order and adjust indices accordingly
            % [sorted_values, sort_order] = sort(nonzero_values{robot_index}, 'descend');
            % nonzero_values{robot_index} = sorted_values;
            % nonzero_indices{robot_index} = nonzero_indices{robot_index}(sort_order);
            % Assign the first nonzero value to Density
        end
        if ~isempty(nonzero_values{robot_index}) && iter==1
            Density(nonzero_indices{robot_index}(1)) = nonzero_values{robot_index}(1);
            visited_nodes = [visited_nodes; nonzero_indices{robot_index}(1)];
        end
    end

    HRob = zeros(1, numRobot); % Reset HRob for each iteration
    for k = 1:numRobot
        robindx = RobotPos(k); % Get robot position
        HRob(k) = Cost(robindx, VOR, robindx, k,0); % Compute the cost for the robot
        
        % Check if HRob is zero and if more nonzero values are available
        if HRob(k) == 0 && current_index(k) < numel(nonzero_values{k})
            % % Move to the next nonzero value
            % current_index(k) = current_index(k) + 1;
            % % visited_nodes = [visited_nodes;nonzero_indices{k};
            % % Update Density: set the previous value to zero
            % if current_index(k) > 1
            %     prev_index = nonzero_indices{k}(current_index(k) - 1);
            %     Density(prev_index) = 0;
            %     % Density2(prev_index) = -10;
            %     if current_index(k)>2
            %         prev_index = nonzero_indices{k}(current_index(k) - 2);
            %         Density(prev_index) = 0;
            %         % Density2(prev_index) = -10;
            %     end
            %     if current_index(k)>3
            %         prev_index = nonzero_indices{k}(current_index(k) - 3);
            %         Density(prev_index) = 0;
            %         % Density2(prev_index) = -10;
            %     end
            % 
            %     % nonzero_indices{k}(current_index(k) - 1) = -10;
            % end

            robot_nodes = find(indx_values == k);
            robot_density = Density(robot_nodes);
            nonzero_indice = robot_nodes(robot_density > 0);
            Density(nonzero_indice) = 0;
            % Set the next nonzero value
            next_index = nonzero_indices{k}(1);
            next_value = nonzero_values{k}(1);
            Density(next_index) = next_value;
            visited_nodes = [visited_nodes; nonzero_indices{k}(1)];
        end
    end
    % HRob(k) = Cost(robindx, VOR, robindx, k); % Compute the cost for the robot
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
    Rob_Cost = [Rob_Cost;HRob];
    HRob=[];
    for k=1:numRobot
        robindx=RobotPos(k);
        HRob(k)=Cost(robindx,VOR,robindx,k,0);
    end
    
    % 
    
    %compute cost for robots' neighbors 
    Hngbr=[];
    for k=1:numRobot
        robindx=RobotPos(k);
        if numRobot==1
            OrgMat = full(adjacency(PDG1));
        else
            OrgMat = full(adjacency(PDG2));
        end
        % comppute the first vectore
        [val indx1]=find(OrgMat(robindx,:)>0);
        cnt=1;
        for p=1:size(indx1,2)
            nebr=indx1(p);
            Hngbr(k).h(p)=Cost(nebr,VOR,robindx,k,1);
        end
    end
    % find the neighbor which is best next pos
    for k=1:numRobot
        robindx=RobotPos(k);
        temph=Hngbr(k).h;
        [val indx]=min(temph);

        if numRobot==1
            OrgMat = full(adjancy(PDG1));
        else
            OrgMat = full(adjacency(PDG2));
        end
        [valngbr indxngbr]=find(OrgMat(robindx,:)>0);
    
        if (val<HRob(k))
            %select next pos for the robot
            NextRobotPos(k)=indxngbr(indx);
            % if ismember(NextRobotPos, specifiedIndices)
            %     Density(NextRobotPos) = 0; 
            % end
        end
    end
    
    HtotalNew=0;
    for k=1:numRobot
        HtotalNew=HtotalNew+HRob(k);
    end
    
    Hiter(iter)=HtotalNew;
    iter=iter+1;
    MoveHistory(iter,:)=NextRobotPos;
    SDRE_Cont(MoveHistory(end-1:end,:),numRobot,Robot_color,mh3,1,VOR,0);
    % if iter>5
    % 
    %     SDRE_Cont(MoveHistory(end-4:end,:),numRobot,Robot_color,mh3,4,VOR,0);
    %     % SDRE_Cont(obstacle_move(end-5:end),1,color(4,:),mh3,4,VOR);
    % else
    %     SDRE_Cont(MoveHistory,numRobot,Robot_color,mh3,iter,VOR,0);
    % end
    if ~isempty(obstacle_moves) && iter>sudden
        SDRE_Cont3(obstacle_moves,numObstacles,obstacle_color,mh3,iter-sudden,VOR, 0);
    end
    % filename = sprintf('%s/step_%d.png', outputDir, iter);
    % saveas(gcf, filename);
    end  
    % return
    
    %%


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%%%%%%%%%%%%%%%%% Plotting

    % Coverage_cost = sum(Rob_Cost, 2)

    num_nodes = 480;
    xlog = cell(2, 1);   % {robot1; robot2}
    xlog{1} = [];        % robot 1's states
    xlog{2} = [];        % robot 2's states

    ulog = cell(2, 1);   % {robot1; robot2}
    ulog{1} = [];        % robot 1's control inputs
    ulog{2} = [];        % robot 2's control inputs
    
    angles = [0, pi/2, pi, 1.5*pi, -pi/2, -pi];
    prev_node = MoveHistory(1,1);
    xlog{1} = [point2(prev_node,1)/10; point2(prev_node,2)/10; pi/2]';
    current_node = MoveHistory(2,1);
    [dist,temp1,temp2] = MPC_mu_cost([point2(prev_node,1)/10; point2(prev_node,2)/10; pi/2], [point2(current_node,1)/10; point2(current_node,2)/10; pi/2], 1, 0);
    xlog{1} = [xlog{1}; temp1];
    ulog{1} = [ulog{1}; temp2];
    

    prev_node = MoveHistory(1,2);
    xlog{2} = [point2(prev_node,1)/10; point2(prev_node,2)/10; -pi/2]';
    current_node = MoveHistory(2,2);
    [dist,temp1,temp2] = MPC_mu_cost([point2(prev_node,1)/10; point2(prev_node,2)/10; -pi/2], [point2(current_node,1)/10; point2(current_node,2)/10; -pi/2], 2, 0);
    xlog{2} = [xlog{2}; temp1];
    ulog{2} = [ulog{2}; temp2];
    idxLog = cell(2,1);
    j_log = cell(2,1);

    MoveHistory = [MoveHistory; repmat(MoveHistory(end,:), 10, 1)];
    for i = 1:size(MoveHistory, 2)
        for j = 2:size(MoveHistory, 1)-1
            j_log{i} = [j_log{i}; size(xlog{i},1), j]
            prev_node = MoveHistory(j-1,i);
            current_node = MoveHistory(j,i);
            next_node = MoveHistory(j+1,i);
            
            idxLog{i} = [idxLog{i}; size(xlog{i},1)];
            % idxLog{2} = [idxLog{2}; size(xlog{2})];
            if current_node==prev_node
                break
            end

            % penalty = 0;
            if (current_node-prev_node) ~= (next_node-current_node)
                % penalty = 1;
                if (current_node-prev_node)==1
                    if (next_node-current_node == 20)
                        % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi/2], [point2(current_node,1); point2(current_node,2); 0], i);
                        
                        [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; 0], i,0);
                        xlog{i} = [xlog{i}; temp1];
                        ulog{i} = [ulog{i}; temp2];
                    elseif (next_node-current_node == -20)
                         % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi/2], [point2(current_node,1); point2(current_node,2); pi], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; pi], i,0);
                         xlog{i} = [xlog{i}; temp1];
                         ulog{i} = [ulog{i}; temp2];
                    end
                end
                    
                if (current_node-prev_node)==-1
                    if (next_node-current_node == 20)
                        % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); -pi/2], [point2(current_node,1); point2(current_node,2); 0], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; 0], i,0);
                         xlog{i} = [xlog{i}; temp1];
                         ulog{i} = [ulog{i}; temp2];
                    elseif (next_node-current_node == -20)
                         % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 1.5*pi], [point2(current_node,1); point2(current_node,2); pi], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; pi], i,0);
                         xlog{i} = [xlog{i}; temp1];
                         ulog{i} = [ulog{i}; temp2];
                    end
                end

                if (current_node-prev_node)==20
                    if (next_node-current_node == 1)
                        % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 0], [point2(current_node,1); point2(current_node,2); pi/2], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; pi/2], i,0);
                        xlog{i} = [xlog{i}; temp1];
                        ulog{i} = [ulog{i}; temp2];
                    elseif (next_node-current_node == -1)
                         % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 0], [point2(current_node,1); point2(current_node,2); -pi/2], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; -pi/2], i,0);
                         xlog{i} = [xlog{i}; temp1];
                         ulog{i} = [ulog{i}; temp2];
                    end
                end

                if (current_node-prev_node)==-20
                    if (next_node-current_node == 1)
                        % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi], [point2(current_node,1); point2(current_node,2); pi/2], i);
                        [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; pi/2], i,0);
                        xlog{i} = [xlog{i}; temp1];
                        ulog{i} = [ulog{i}; temp2];
                    elseif (next_node-current_node == -1)
                         % [dist,temp,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi], [point2(current_node,1); point2(current_node,2); 1.5*pi], i);
                         [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(current_node,1)/10; point2(current_node,2)/10; 1.5*pi], i,0);
                         xlog{i} = [xlog{i}; temp1];
                         ulog{i} = [ulog{i}; temp2];
                    end

                end
            
                
            else
                while (current_node-prev_node) == (next_node-current_node) && (j<size(MoveHistory, 1)-1) 
                        
                      j = j+1;
                      prev_node = MoveHistory(j-1,i);
                      current_node = MoveHistory(j,i);
                      next_node = MoveHistory(j+1,i);
                      
                      if ismember(current_node, specifiedIndices)
                          j = j-1;
                          prev_node = MoveHistory(j-1,i);
                          current_node = MoveHistory(j,i);
                          next_node = MoveHistory(j+1,i);
                           break
                      end
                      if (current_node-prev_node) ~= (next_node-current_node)
                           j = j-1;
                            prev_node = MoveHistory(j-1,i);
                            current_node = MoveHistory(j,i);
                            next_node = MoveHistory(j+1,i);
                           break
                      end
                end
            end
            [~, idx] = min(abs(angles - xlog{i}(end,3)));  % find closest angle
            % if angles(idx)==-pi
            %     angles(idx)=pi;
            % end
            xlog{i}(end,3) = angles(idx);         % update to nearest
            if current_node==next_node
                [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(next_node,1)/10; point2(next_node,2)/10; angles(idx)], i,1);
            else
                [dist,temp1,temp2] = MPC_mu_cost(xlog{i}(end,:)', [point2(next_node,1)/10; point2(next_node,2)/10; angles(idx)], i,0);
            end
            
           
            xlog{i} = [xlog{i}; temp1];
            ulog{i} = [ulog{i}; temp2];
            % out{i} = plot(10*temp1(:,1), 10*temp1(:,2), 'color',Robot_color(1,:),'LineWidth',2);
            
        end
    end

%%
close all
% obstacle_moves = {
%     [467 447 446 445 445 444 443 442 422 402 382 362 342 322 302 282 262]
%     [7 27 47 67 87 107 127 147]
%     [472 471 451 431 430, 410, 390, 370, 350, 330, 310, 290, 270]
%     [ 292 272 252]
%     [12 32 52 53 54 55 56 57 77]
%     [475 455 435 415 416 417 418 418 418 418 438 458 478]
%     % [207 187 167 147 127 107]
%     % [9 29 49 69 89 109 129 149 169 189]
%     % [9, 29, 49, 69, 89, 109, 129, 149, 169, 189, 209, 229, 249, 269, 289, 309, 329, 349, 369 ]
%     };

    

    for i = 1:size(Rob_Cost, 2)
        for j = 1:size(Rob_Cost, 1)-1
            if Rob_Cost(j, i) == 0
                Rob_Cost(1:j, i) = Rob_Cost(1:j, i) + Rob_Cost(j+1, i)* ones(size(Rob_Cost(1:j, i)));
                % if count == 1
                %     Rob_Cost(1:j, i) = Rob_Cost(1:j, i) -  19,494.5 * ones(size(Rob_Cost(1:j, i)));
                %     count =2;
                % end
            end
        end
    end
    
    if ~isempty(obstacle_moves)
        penalty = [5*10^6 2.7*10^6 4*10^6 1*10^6 2*10^6];
        for i =1:size(obstacle_moves,1)-1
            if i==1 || i==2
                idxLast = find( Rob_Cost(:,1)~=0 , 1 , 'last' );
                Rob_Cost(suddens(i):idxLast,1) = Rob_Cost(suddens(i):idxLast,1) + penalty(i)*ones(size(Rob_Cost(suddens(i):idxLast,1)))
            else
                idxLast = find( Rob_Cost(:,2)~=0 , 1 , 'last' );
                Rob_Cost(suddens(i):idxLast,2) = Rob_Cost(suddens(i):idxLast,2) + penalty(i)*ones(size(Rob_Cost(suddens(i):idxLast,2)))
            end
        end
    end

    xy_MoveHistory = cell(2, 1); 
    xy_MoveHistory{1} = [];
    xy_MoveHistory{2} = [];

    for i = 1:size(MoveHistory, 2)
        for j = 1:size(MoveHistory, 1)
            xy_MoveHistory{i} = [xy_MoveHistory{i}; point2(MoveHistory(j,i),1)/10, point2(MoveHistory(j,i),2)/10];
        end
    end
    % suddens = [0 11 31 16 0 13];
    if ~isempty(obstacle_moves)
        obstacle_xy = cell(size(obstacle_moves,1),1);
        for i = 1:size(obstacle_moves,1)
            for j = 1:size(obstacle_moves{i},2)-1
                current_node = obstacle_moves{i}(j);
                next_node = obstacle_moves{i}(j+1);
                if i==1 || i==2
                    n = j_log{1}(j+suddens(i)+1,1) - j_log{1}(j+suddens(i),1);
                else
                    n = j_log{2}(j+suddens(i)+1,1) - j_log{2}(j+suddens(i),1);
                end

                if i==2
                    [];
                end
                x = linspace(double(points(current_node,1))/10, double(points(next_node,1))/10, n);
                y =  linspace(double(points(current_node,2))/10, double(points(next_node,2))/10, n);

                if (current_node - next_node) ==1
                    theta = pi/2 * ones(n,1);
                elseif (current_node - next_node) ==-1
                    theta = 1.5*pi * ones(n,1);
                elseif (current_node - next_node) == 20
                    theta = 0 * ones(n,1);
                elseif (current_node - next_node) ==-20
                    theta = pi * ones(n,1);
                end
                theta = theta(1)*ones(n,1);
                obstacle_xy{i} = [obstacle_xy{i}; x',y',theta];
            end
        end

        if  ~isequal( j_log{1}(1,:), [0 1] )
            j_log{1} = [ 0 1; j_log{1} ];
            j_log{2} = [ 0 1; j_log{2} ];
        end

        t_obstacle = cell(size(obstacle_moves,1),1);
        for i = 1:size(obstacle_moves,1)
            if i==1 || i==6
                t_obstacle{i} = (j_log{1}(suddens(i)+1,1)*0.2):0.2:size(obstacle_xy{i},1)*0.2 + (j_log{1}(suddens(i)+1,1)*0.2)- 0.2;
            else
                t_obstacle{i} = (j_log{2}(suddens(i)+1,1)*0.2):0.2:size(obstacle_xy{i},1)*0.2 + (j_log{2}(suddens(i)+1,1)*0.2)- 0.2;
            end
        end
    end
    % Number of robots
    K = numel(idxLog);

    % Find the total timeline length we need
    % T = max( cellfun(@(v) v(end), idxLog) );
    T = max( size(xlog{1},1), size(xlog{2},1) );
    % Initialize the coverage‐cost vector
    Coverage_cost = zeros(T,1);
    Rob_Cost = [ Rob_Cost; zeros(100, 2)  ];
    % Loop over robots
    for k = 1:K
        ik = idxLog{k};       % e.g. a 71×1 or 72×1 vector
        
        prev = 0;              % end of last covered segment

        % Loop over each matched index for robot k
        for j = 2:length(ik)
            if k==2
                [];
            end
            curr = ik(j);
            ck = Rob_Cost(j,k);      % scalar cost for robot k
            % Add cost ck to the segment (prev+1) through curr
            Coverage_cost(prev+1 : curr) = Coverage_cost(prev+1 : curr) + ck*ones(size(Coverage_cost(prev+1 : curr)));
            prev = curr;

        end
    end
    

    x_lim = 2800;
    figure;
    t = 0:0.2:(size(Coverage_cost,1)-1)*0.2;
    plot(t', Coverage_cost, 'LineWidth', 1.2);
    xlabel('$t$ (s)',      ...
       'Interpreter','latex');
    ylabel('$\mathcal{H}$',      ...
       'Interpreter','latex');

    xlim([[0,x_lim]])


        mh10 = figure;
    imshow(map);
    hold on;

    figure(mh10)
    axis on  
    set(gca, 'XAxisLocation', 'top')
    ax = gca;
    xticks = ax.XTick;
    yticks = ax.YTick;
    ax.XTickLabel = xticks / 10;
    ax.YTickLabel = yticks / 10;
    
    hold on
    out = cell(1, 2);    % N = how many plots you expect
    out{1} = plot(xlog{1}(:,1)*10, xlog{1}(:,2)*10, 'color',Robot_color(1,:),'LineWidth',2);
    out{2} = plot(xlog{2}(:,1)*10, xlog{2}(:,2)*10, 'color',Robot_color(2,:),'LineWidth',2);
    
         % (1) Build time vectors & align true vs. estimated controls
        % -----------------------------------------------------------
        % U_estimate has one row per iteration (N_iter × 2),
        % whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
        %
        % Let N_iter = number of rows in U_estimate
        u_log = ulog{1}
        N_iter = size(u_log, 1);
        T=0.2;
                % Common formatting for all axes
        fs     = 12;       % font size
        lw     = 1.2;       % line width
        mkrSz  = 4;       % marker size if needed
        % Example colors
        col1 = Robot_color(1,:);   % blue
        col2 = Robot_color(2,:);   % orange
        % Build a time vector for each “control step.”  If your sampling time is T,
        % and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
        t_ctrl = (0:length(u_log(1 : N_iter, :))-1)' * T;  
        %
        % Extract the “true” controls that correspond to each iteration:
        %  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
        % So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
        u_true  = u_log(1 : N_iter, :);   % size = [N_iter × 2]
        
        
        % (2) Plot controls in one figure with 2 subplots
        % ------------------------------------------------
        control_fig = figure; clf;
        
        % Subplot 1: linear velocity v
        subplot(2,1,1);
        plot(t_ctrl, u_true(:,1),    'color',  col1,   'LineWidth', lw); hold on;
  
        xlim([[0,x_lim]])
        % plot(t_ctrl, u_log_nom(:,1),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
        % xlabel('Time [s]');
        % ylabel('v [m/s]');
        ylabel('$v(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        legend('Robot 1')
        % legend('u\_log ','u\_nom','Location','best');
        % title('Control → linear velocity v');
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        
        % Subplot 2: angular velocity ω
        subplot(2,1,2);
        plot(t_ctrl, u_true(:,2),   'color',  col1,   'LineWidth', lw); hold on;

        xlim([[0,x_lim]])
        % plot(t_ctrl, u_log_nom(:,2),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
        % ylabel('\omega [rad/s]');
        ylabel('$\omega(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t [s]$', 'Interpreter', 'latex', 'FontSize', fs);
        ylim([-1,1])
        % legend('u\_log (true)','U\_estimate','Location','best');
        % title('Control → angular velocity \omega');
        grid on;


        % Build t_state as you already do:
        x_log = xlog{1}
        t_state = (0:size(x_log,1)-1)' * T;
        
        % Now plot both together:
        states_fig = figure
        hold on
        % Subplot 1: x‐position
        subplot(3,1,1);
        hold on
        ax_r1 = plot(t_state, x_log(:,1),  'color',  col1,  'LineWidth', lw); hold on;
        if ~isempty(obstacle_moves)
            for  i = 1:size(obstacle_moves,1)
                ax_o = plot(t_obstacle{i}, obstacle_xy{i}(:,1),    'color',  obstacle_color,   'LineWidth', lw);
            end
        end
        xlim([[0,x_lim]])
        % plot(t_state, x_nom_log(:,1),'r--', 'LineWidth', 1.5);
        % xlabel('Time [s]');
        ylabel('$x(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        legend('Robot 1')
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        % legend('Nominal MPC', 'Robust MPC');
        % Subplot 2: y‐position
        subplot(3,1,2);
        hold on
        ax2 = plot(t_state, x_log(:,2),  'color',  col1,  'LineWidth', lw); hold on;
        if ~isempty(obstacle_moves)
            for  i = 1:size(obstacle_moves,1)
                plot(t_obstacle{i}, obstacle_xy{i}(:,2),    'color',  obstacle_color,   'LineWidth', lw);
            end
        end
        xlim([[0,x_lim]])
        ylabel('$y(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});
        grid on;
        
        % Subplot 3: theta (heading)
        subplot(3,1,3);
        hold on
        ax3 = plot(t_state, x_log(:,3),  'color',  col1,  'LineWidth', lw); hold on;
        if ~isempty(obstacle_moves)
            for  i = 1:size(obstacle_moves,1)
                plot(t_obstacle{i}, obstacle_xy{i}(:,3),    'color',  obstacle_color,   'LineWidth', lw);
            end
        end
        xlim([[0,x_lim]])
        ylabel('$\theta(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t$ [s]', 'Interpreter', 'latex', 'FontSize', fs);
        grid on;
        
        




             % (1) Build time vectors & align true vs. estimated controls
        % -----------------------------------------------------------
        % U_estimate has one row per iteration (N_iter × 2),
        % whereas u_log has one extra initial row.  We drop u_log(1,:) to align.
        %
        % Let N_iter = number of rows in U_estimate
        u_log = ulog{2}
        N_iter = size(u_log, 1);


        % Build a time vector for each “control step.”  If your sampling time is T,
        % and you started at t=0, then the i-th MHE estimate corresponds to time (i)*T.
        t_ctrl = (0:length(u_log(1 : N_iter, :))-1)' * T;  
        %
        % Extract the “true” controls that correspond to each iteration:
        %  u_log = [u0_initial; u( iteration 1 ); u( iteration 2 ); …]
        % So u_log(2 : N_iter+1, :) are the true controls at times T, 2T, …, N_iter*T.
        u_true  = u_log(1 : N_iter, :);   % size = [N_iter × 2]
        
        
        % (2) Plot controls in one figure with 2 subplots
        % ------------------------------------------------
        figure(control_fig); 
        
        % Subplot 1: linear velocity v
        subplot(2,1,1);
        hold on
        plot(t_ctrl, u_true(:,1),    'color',  col2,   'LineWidth', lw); hold on;

        % plot(t_ctrl, u_log_nom(:,1),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,1),     'r--',  'LineWidth', 1.5);
        % xlabel('Time [s]');
        % ylabel('v [m/s]');
        ylabel('$v(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        legend('Robot 1', 'Robot 2')
        % legend('u\_log ','u\_nom','Location','best');
        % title('Control → linear velocity v');
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        
        % Subplot 2: angular velocity ω
        subplot(2,1,2);
        hold on
        plot(t_ctrl, u_true(:,2),   'color',  col2,   'LineWidth', lw); hold on;
        % plot(t_ctrl, u_log_nom(:,2),    'r--',   'LineWidth', 1.2); hold on;
        % plot(t_ctrl, u_est(:,2),     'r--',  'LineWidth', 1.5);
        % ylabel('\omega [rad/s]');
        ylabel('$\omega(t)$ [m/s]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t [s]$', 'Interpreter', 'latex', 'FontSize', fs);
        % legend('u\_log (true)','U\_estimate','Location','best');
        % title('Control → angular velocity \omega');
        grid on;

        
        % Build t_state as you already do:
        x_log = xlog{2}
        t_state = (0:size(x_log,1)-1)' * T;
        
        % Now plot both together:
        figure( states_fig)
        hold on
        % Subplot 1: x‐position
        subplot(3,1,1);
        hold on
        ax_r2 = plot(t_state, x_log(:,1),  'color',  col2,  'LineWidth', lw); hold on;
        % plot(t_state, x_nom_log(:,1),'r--', 'LineWidth', 1.5);
        % xlabel('Time [s]');
        ylabel('$x(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        % legend([ax_r1,ax_r2,ax_o],{'Robot 1','Robot 2','Obstacle'})
        % legend('Robot 1', 'Robot 2')
        xticklabels({});  % remove x‐tick labels for upper plots
        grid on;
        % legend('Nominal MPC', 'Robust MPC');
        % Subplot 2: y‐position
        subplot(3,1,2);
        hold on
        ax2 = plot(t_state, x_log(:,2),  'color',  col2,  'LineWidth', lw); hold on;
        
        ylabel('$y(t)$ [m]', 'Interpreter', 'latex', 'FontSize', fs);
        xticklabels({});
        grid on;
        
        % Subplot 3: theta (heading)
        subplot(3,1,3);
        hold on
        ax3 = plot(t_state, x_log(:,3),  'color',  col2,  'LineWidth', lw); hold on;
        ylabel('$\theta(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', fs);
        xlabel('$t$ [s]', 'Interpreter', 'latex', 'FontSize', fs);
        grid on;
        
        


        figure(mh10)
    for i=1:length(specifiedIndices)
        x=double(points(specifiedIndices(i),1));
        y=double(points(specifiedIndices(i),2));
        hold on
        out4 = plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
    end
    
    % if isempty(obstacle_moves)
    %     lgd = legend([out{1}, out{2}, out4], "Robot 1", "Robot 2","Objectives", 'NumColumns', 3, 'Location', 'southeast', 'FontSize', 10)
    %     % lgd.Position = [0.1396    0.0364    0.6604    0.0204];
    % end
    
    out1 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh10,iter,VOR,1);
    out2 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh10,iter,VOR,1);


    % figure(mh3)
    % Voronoi(N,VOR,Robot_color);
    % out2 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh3,iter,VOR,1);
    % Showrobot(RobotPos,numRobot,Robot_color,mh2);
    % Voronoi(N,VOR,Robot_color);
    for i=1:length(specifiedIndices)
        x=double(points(specifiedIndices(i),1));
        y=double(points(specifiedIndices(i),2));
        hold on
        out4 = plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
    end
    
    if isempty(obstacle_moves)
        lgd = legend([out{1}, out{2}, out4], "Robot 1", "Robot 2","Objectives", 'NumColumns', 3, 'Location', 'southeast', 'FontSize', 10)
        % lgd.Position = [0.1396    0.0364    0.6604    0.0204];
    end


  
    
    % plot(xlog{1}(:,1), xlog{1}(:,2), 'color',Robot_color(1,:),'LineWidth',2);

    % plot(xlog{2}(:,1), xlog{2}(:,2), 'color',Robot_color(2,:),'LineWidth',2);
    % Showrobot(RobotPos,numRobot,Robot_color,mh);
    
    % out1 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh10,iter,VOR,1);
    figure(mh10)
    % Voronoi(N,VOR,Robot_color);
    % out2 = SDRE_Cont(MoveHistory,numRobot,Robot_color,mh10,iter,VOR,1);
    % Showrobot(RobotPos,numRobot,Robot_color,mh2);
    % Voronoi(N,VOR,Robot_color);
    for i=1:length(specifiedIndices)
        x=double(points(specifiedIndices(i),1));
        y=double(points(specifiedIndices(i),2));
        hold on
        out4 = plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
    end



    figure(mh10)
    % lgd2 = legend([out2{1}, out2{2}], "UGV 1", "UGV 2", 'Location', 'southeast', 'FontSize', 10)
    lgd2.Position = [0.1253    0.0851    0.3302    0.0204];
    if ~isempty(obstacle_moves)
        out = SDRE_Cont3(obstacle_moves,numObstacles,obstacle_color,mh10,iter,VOR, 1);
        lgd = legend([out1{1}, out1{2}, out, out4], "Robot 1", "Robot 2","Obstacle","Objectives", 'NumColumns', 3, 'Location', 'southeast', 'FontSize', 10)
        % lgd.Position = [0.1396    0.0364    0.6604    0.0204];
    end






    % figure
    % plot(1:iter-1,Hiter,'g','LineWidth',2);
    % grid on;
    % xlabel('Iterations');
    % ylabel('H');

    if Muddy_mode
        figure(mh);
        % Add the color bar
        colormap(muddy_gradient); % Use the gradient as colormap
        cbar = colorbar;          % Add color bar
        caxis([min(Soil_weight), max(Soil_weight)]); % Set limits to min/max Soil_weight
        ylabel(cbar, 'Muddy Weight'); % Label for the color bar
    end
    % figure(mh)
    % for i=1:length(specifiedIndices)
    %     x=double(points(specifiedIndices(i),1));
    %     y=double(points(specifiedIndices(i),2));
    %     hold on
    %     obj = plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
    % end

      figure(mh)
    lgd =  legend([out1{1}, out1{2}, out4, out], "UGV 1", "UGV 2","Objectives", "Obstacle",'NumColumns', 2, 'Location', 'southeast', 'FontSize', 12)
    % lgd.Position =  [0.1408    0.0354    0.5375    0.0205];
    figure(mh3)
    for i=1:length(specifiedIndices)
        x=double(points(specifiedIndices(i),1));
        y=double(points(specifiedIndices(i),2));
        hold on
        plot(x, y, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'black', 'Color', 'black'); % Target point marker
    end
    % Plot the cost functions for all robots
    figure;
    count = 1;
    % temp = 1;
    for i = 1:size(Rob_Cost, 2)
        for j = 1:size(Rob_Cost, 1)-1
            if Rob_Cost(j, i) == 0
                Rob_Cost(1:j, i) = Rob_Cost(1:j, i) + Rob_Cost(j+1, i)* ones(size(Rob_Cost(1:j, i)));
                % if count == 1
                %     Rob_Cost(1:j, i) = Rob_Cost(1:j, i) -  19,494.5 * ones(size(Rob_Cost(1:j, i)));
                %     count =2;
                % end
            end
        end
    end
% Rob_Cost(1:10, 1) = Rob_Cost(1:10, 1) - (19494.5/2) * ones(size(Rob_Cost(1:10, 1)));
% Rob_Cost(1:10, 2) = Rob_Cost(1:10, 2) - (19494.5/2) * ones(size(Rob_Cost(1:10, 2)));
% 
% Rob_Cost(16, 1) = Rob_Cost(15, 1) +  1000 ;
% Rob_Cost(21, 2) = Rob_Cost(20, 2) + 1250;

    hold on; % To overlay plots
    for i = 1:size(Rob_Cost, 2)
        plot(1:iter-1, Rob_Cost(:, i), 'LineWidth', 1.5, 'color',Robot_color(i,:),'DisplayName', ['UGV ' num2str(i)]);
    end
    figure
     plot(1:iter-1, Rob_Cost(:, 1) + Rob_Cost(:, 1), 'LineWidth', 1.5)
        
    % Customize the plot
    xlabel('Iteration', 'FontSize', 12, 'Interpreter','latex');
    ylabel('$\mathcal{H}$', 'FontSize', 12,'Interpreter','latex');
    % title('Cost Function of Multiple Robots');
    legend('show', 'FontSize', 10); % Display legend with robot labels
    grid on;
    mh4 = figure;
    % Agent1 trajectory
    [e1, e2]=ind2sub([rows,cols],MoveHistory(:,1));
    % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    path1 = [e1,e2,(1:iter)'];
    out1 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, Robot_color(1,:));

    % Agent2 trajectory 
    [e1, e2]=ind2sub([rows,cols],MoveHistory(:,2));
    % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    path1 = [e1,e2,(1:iter)'];
    out2 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, Robot_color(2,:));
    

    for i=1:numel(obstacle_moves)
        [e1, e2]=ind2sub([rows,cols],obstacle_moves{i});
        % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
        path1 = [e1',e2',((sudden+1):(sudden+length(obstacle_moves{i})))'];
        out3 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, obstacle_color);
    end
    % % Obstacle1 trajectory
    % [e1, e2]=ind2sub([rows,cols],obstacle_moves{1});
    % % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    % path1 = [e1',e2',((sudden+1):(sudden+length(obstacle_moves{1})))'];
    % out3 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, obstacle_color);
    % 
    % % Obstacle2 trajectory
    % [e1, e2]=ind2sub([rows,cols],obstacle_moves{2});
    % % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    % path1 = [e1',e2',((sudden+1):(sudden+length(obstacle_moves{2})))'];
    % out4 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, obstacle_color);
    % 
    % % Obstacle3 trajectory
    % % obstacle_moves{3} = [60, 59, 58, 57, 56, 36, 16]; 
    % [e1, e2]=ind2sub([rows,cols],obstacle_moves{3});
    % % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')
    % path1 = [e1',e2',((sudden+1):(sudden+length(obstacle_moves{3})))'];
    % out5 = plot_highlighted_cube(rows, cols, iter,path1 ,mh4, obstacle_color);

    hold on
    [e1, e2]=ind2sub([rows,cols],specifiedIndices);
    % path1 = sub2ind([rows,cols,iter], e1,e2,(1:iter)')

    % plot(endX, endY, 'o', 'MarkerSize', 8, 'MarkerFaceColor', color, 'Color', color); % End point marker

    legend([out1, out2, out3], "UGV1", "UGV2", "Obstacles")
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


