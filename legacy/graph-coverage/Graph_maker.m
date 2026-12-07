% clc
% close all
% clear

%% 
function G = Graph_maker(rows, cols, slopeFactor)
% Parameters
% rows = 5; % Number of rows in the grid
% cols = 5; % Number of columns in the grid
N = 3;    % Number of next edges to assign decreasing weights
highWeight = 1e6; % Weight for the edge with the obstacle
decayFactor = 10; % Factor for reducing weights for future edges

% Create the directed graph
s = []; % Source nodes
t = []; % Target nodes
weights = []; % Edge weights
weight = ones(1, rows-1);
% for i = 1:rows-1
%     weight(i) = exp(slopeFactor * i);
% end
% Add edges for alternating column directions
for j = 1:cols
    for i = 1:rows
        node = sub2ind([rows, cols], i, j);
            % Horizontal edges
         % Horizontal edges (odd rows: left, even rows: right)
        if mod(i, 2) == 1 % Odd rows: Right-to-left
            if j > 1
                left_node = sub2ind([rows, cols], i, j - 1);
                s = [s; node];
                t = [t; left_node];
                % weights = [weights; i]; % Ramp weight based on row
                weights = [weights; 1]; % Exponential ramp
            end
        else % Even rows: Left-to-right
            if j < cols
                right_node = sub2ind([rows, cols], i, j + 1);
                s = [s; node];
                t = [t; right_node];
                % weights = [weights; i]; % Ramp weight based on row
                weights = [weights; 1]; % Exponential ramp
            end
        end
        % Alternate direction for vertical edges
        if mod(j, 2) == 1 % Odd columns: Down-to-up
            if i > 1
                up_node = sub2ind([rows, cols], i - 1, j);
                s = [s; node];
                t = [t; up_node];
                % weights = [weights; i]; % Ramp weight based on row
                weights = [weights; weight(i-1)]; % Exponential ramp
            end
        else % Even columns: Up-to-down
            if i < rows
                down_node = sub2ind([rows, cols], i + 1, j);
                s = [s; node];
                t = [t; down_node];
                % weights = [weights; i]; % Ramp weight based on row
                weights = [weights; weight(end-i+1)]; % Exponential ramp
            end
        end
    end
end

% % Create graph object
% weights = ones(size(s,1), 1); % Default weights
G = digraph(s, t, weights);

% Create x and y coordinates for each node
[x, y] = meshgrid(1:cols, 1:rows);
nodeCoordinates = [x(:), y(:)]; % Use negative y for correct orientation

% Plot the graph with specified node positions
figure;
p = plot(G, 'XData', nodeCoordinates(:,1), 'YData', nodeCoordinates(:,2), ...
         'EdgeLabel', G.Edges.Weight, 'ArrowSize', 12);

title('Directed Grid Graph with Edge Weights and Directions');
xlabel('X Coordinate');
ylabel('Y Coordinate');
axis equal;
grid on;
end

% 
% 
% %%
% 
% 
% % Define moving obstacle's path (sequence of nodes)
% obstaclePath = [sub2ind([rows, cols], 2, 2), sub2ind([rows, cols], 3, 2); % Start
%                 sub2ind([rows, cols], 3, 2), sub2ind([rows, cols], 4, 2);
%                 sub2ind([rows, cols], 4, 2), sub2ind([rows, cols], 5, 2)]; % Example path
% 
% % Simulate obstacle moving
% for t = 1:size(obstaclePath, 1)
%     % Reset weights to default
%     weights(:) = 1;
% 
%     % Apply high weight to the current edge
%     currentEdge = obstaclePath(t, :);
%     edgeIndex = find(G.Edges.EndNodes(:,1) == currentEdge(1) & ...
%                      G.Edges.EndNodes(:,2) == currentEdge(2));
%     if ~isempty(edgeIndex)
%         weights(edgeIndex) = highWeight;
%     end
% 
%     % Apply decreasing weights to the next N edges in the path
%     for n = 1:N
%         nextEdgeIdx = t + n;
%         if nextEdgeIdx <= size(obstaclePath, 1)
%             nextEdge = obstaclePath(nextEdgeIdx, :);
%             edgeIndex = find(G.Edges.EndNodes(:,1) == nextEdge(1) & ...
%                              G.Edges.EndNodes(:,2) == nextEdge(2));
%             if ~isempty(edgeIndex)
%                 weights(edgeIndex) = highWeight / (decayFactor^n);
%             end
%         end
%     end
% 
%     % Update the graph with new weights
%     G.Edges.Weight = weights;
% 
%     % Create x and y coordinates for each node to ensure symmetry
%     [x, y] = meshgrid(1:cols, 1:rows);
%     nodeCoordinates = [x(:), -y(:)]; % Negative y for correct orientation
% 
%     % Plot the graph with specified node positions
%     figure;
%     p = plot(G, 'XData', nodeCoordinates(:,1), 'YData', nodeCoordinates(:,2), ...
%          'EdgeLabel', G.Edges.Weight);
% 
% 
% 
%     title(['Graph at Time Step t = ', num2str(t)]);
%     pause(1); % Pause to simulate time
% end
% 
% 
% 
% % %%
% % % Number of rows and columns
% % rows = 7; % Adjust as needed
% % cols = 7;
% % 
% % % Create the directed graph
% % s = []; % Source nodes
% % t = []; % Target nodes
% % 
% % % Add edges for alternating column directions
% % for j = 1:cols
% %     for i = 1:rows
% %         node = sub2ind([rows, cols], i, j);
% %         % Right edge
% %         if j < cols
% %             right_node = sub2ind([rows, cols], i, j + 1);
% %             s = [s; node];
% %             t = [t; right_node];
% %         end
% %         % Alternate direction for vertical edges
% %         if mod(j, 2) == 1 % Odd columns: Down-to-up
% %             if i > 1
% %                 up_node = sub2ind([rows, cols], i - 1, j);
% %                 s = [s; node];
% %                 t = [t; up_node];
% %             end
% %         else % Even columns: Up-to-down
% %             if i < rows
% %                 down_node = sub2ind([rows, cols], i + 1, j);
% %                 s = [s; node];
% %                 t = [t; down_node];
% %             end
% %         end
% %     end
% % end
% % 
% % % Create graph object
% % G = digraph(s, t);
% % 
% % % Assign weights to edges (default = 1)
% % numEdges = numedges(G);
% % weights = ones(numEdges, 1); % Default weight for all edges
% % 
% % % Define obstacle edges by their source-target pair
% % obstacleEdges = [sub2ind([rows, cols], 2, 2), sub2ind([rows, cols], 3, 2); % Example obstacle
% %                  sub2ind([rows, cols], 4, 4), sub2ind([rows, cols], 3, 4)]; % Add more obstacles if needed
% % 
% % % Assign high weight to obstacle edges
% % for k = 1:size(obstacleEdges, 1)
% %     edgeIndex = find(G.Edges.EndNodes(:,1) == obstacleEdges(k,1) & ...
% %                      G.Edges.EndNodes(:,2) == obstacleEdges(k,2));
% %     if ~isempty(edgeIndex)
% %         weights(edgeIndex) = 1e6; % High weight for obstacle
% %     end
% % end
% % 
% % % Add weights to the graph
% % G.Edges.Weight = weights;
% % 
% % 
% % % Create x and y coordinates for each node to ensure symmetry
% % [x, y] = meshgrid(1:cols, 1:rows);
% % nodeCoordinates = [x(:), y(:)]; % Negative y for correct orientation
% % 
% % % Plot the graph with specified node positions
% % % figure;
% % % p = plot(G, 'XData', nodeCoordinates(:,1), 'YData', nodeCoordinates(:,2), ...
% % %          'EdgeLabel', G.Edges.Weight);
% % % title('Directed Grid Graph with Obstacles');
% % % 
% % % Plot the graph
% % figure;
% % p = plot(G);
% % title('Directed Grid Graph with Obstacles');
% % 
% % % % Highlight obstacle edges
% % % % highlight(p, obstacleEdges(:,1), obstacleEdges(:,2), 'EdgeColor', 'r', 'LineWidth', 2);
% % % 
% % 
% % 
