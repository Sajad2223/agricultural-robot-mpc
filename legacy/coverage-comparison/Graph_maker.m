function G = Graph_maker(rows, cols, robIdx)
    N = 3;             
    highWeight = 1e6;  
    decayFactor = 10;  

    load point2.txt  
    divider = 1;

    cellS = cell(cols,1);
    cellT = cell(cols,1);
    cellW = cell(cols,1);

    parfor j = 1:cols
        localS = [];
        localT = [];
        localW = [];

        for i = 1:rows
            node = sub2ind([rows, cols], i, j);
            % Horizontal edges
            if mod(i, 2) == 1  % Odd rows: Right-to-left
                if j > 1
                    left_node = sub2ind([rows, cols], i, j - 1);
                    localS = [localS; node];
                    localT = [localT; left_node];
                    % Compute distance using RSMPC_cost
                    x_sim    = [point2(localT(end),1)/10; point2(localT(end),2)/10; pi];
                    x_target = [point2(localS(end),1)/10; point2(localS(end),2)/10; pi];
                    % dist = RMPC_cost(x_sim, x_target, robIdx);
                    [dist,~,~] = MPC_mu_cost(x_sim, x_target, robIdx, 0);
                    localW = [localW; dist/divider];
                end
            else  % Even rows: Left-to-right
                if j < cols
                    right_node = sub2ind([rows, cols], i, j + 1);
                    localS = [localS; node];
                    localT = [localT; right_node];
                    x_sim    = [point2(localT(end),1)/10; point2(localT(end),2)/10; 0];
                    x_target = [point2(localS(end),1)/10; point2(localS(end),2)/10; 0];
                    % dist = RMPC_cost(x_sim, x_target, robIdx);
                    [dist,~,~] = MPC_mu_cost(x_sim, x_target, robIdx, 0);
                    localW = [localW; dist/divider];
                end
            end

            % Vertical edges (alternating directions based on column parity)
            if mod(j, 2) == 1  % Odd columns: Down-to-up
                if i > 1
                    up_node = sub2ind([rows, cols], i - 1, j);
                    localS = [localS; node];
                    localT = [localT; up_node];
                    x_sim    = [point2(localT(end),1)/10; point2(localT(end),2)/10; pi/2];
                    x_target = [point2(localS(end),1)/10; point2(localS(end),2)/10; pi/2];
                    % dist = RMPC_cost(x_sim, x_target, robIdx);
                    [dist,~,~] = MPC_mu_cost(x_sim, x_target, robIdx, 0);
                    localW = [localW; dist/divider];
                end
            else  % Even columns: Up-to-down
                if i < rows
                    down_node = sub2ind([rows, cols], i + 1, j);
                    localS = [localS; node];
                    localT = [localT; down_node];
                    x_sim    = [point2(localT(end),1)/10; point2(localT(end),2)/10; 3*pi/2];
                    x_target = [point2(localS(end),1)/10; point2(localS(end),2)/10; 3*pi/2];
                    % dist = RMPC_cost(x_sim, x_target, robIdx);
                    [dist,~,~] = MPC_mu_cost(x_sim, x_target, robIdx, 0);
                    localW = [localW; dist/divider];
                end
            end
        end
        % Store local results into cell arrays
        cellS{j} = localS;
        cellT{j} = localT;
        cellW{j} = localW;
    end

    % Concatenate results from all workers
    s = vertcat(cellS{:});
    t = vertcat(cellT{:});
    weights = vertcat(cellW{:});

    G = digraph(s, t, weights);

    [x, y] = meshgrid(1:cols, 1:rows);
    nodeCoordinates = [x(:), y(:)];

    figure;
    p = plot(G, 'XData', nodeCoordinates(:,1), 'YData', nodeCoordinates(:,2), ...
             'EdgeLabel', G.Edges.Weight, 'ArrowSize', 12);
    title('Directed Grid Graph with Edge Weights and Directions');
    xlabel('X Coordinate');
    ylabel('Y Coordinate');
    axis equal;
    grid on;
end



%%
% function G = Graph_maker(rows, cols)
% % Parameters
% % rows = 5; % Number of rows in the grid
% % cols = 5; % Number of columns in the grid
% N = 3;    % Number of next edges to assign decreasing weights
% highWeight = 1e6; % Weight for the edge with the obstacle
% decayFactor = 10; % Factor for reducing weights for future edges
% 
% % Create the directed graph
% s = []; % Source nodes
% t = []; % Target nodes
% weights = []; % Edge weights
% weight = ones(1, rows-1);
% load point2.txt
% divider = 10;
% % for i = 1:rows-1
% %     weight(i) = exp(slopeFactor * i);
% % end
% % Add edges for alternating column directions
% for j = 1:cols
%     for i = 1:rows
%         node = sub2ind([rows, cols], i, j);
%             % Horizontal edges
%          % Horizontal edges (odd rows: left, even rows: right)
%         if mod(i, 2) == 1 % Odd rows: Right-to-left
%             if j > 1
%                 left_node = sub2ind([rows, cols], i, j - 1);
%                 s = [s; node];
%                 t = [t; left_node];
%                 dist = sqrt( (point2(t(end),1)- point2(s(end),1))^2 + (point2(t(end),2)- point2(s(end),2))^2 );
%                 % x_sim = [point2(t(end),1); point2(t(end),2); 0];
%                 % x_target = [point2(s(end),1); point2(s(end),2); 0];
%                 % dist = RSMPC_cost(x_sim, x_target);
%                 weights = [weights; dist/divider];
%             end
%         else % Even rows: Left-to-right
%             if j < cols
%                 right_node = sub2ind([rows, cols], i, j + 1);
%                 s = [s; node];
%                 t = [t; right_node];
%                 dist = sqrt( (point2(t(end),1)- point2(s(end),1))^2 + (point2(t(end),2)- point2(s(end),2))^2 );
%                 % x_sim = [point2(t(end),1); point2(t(end),2); 0];
%                 % x_target = [point2(s(end),1); point2(s(end),2); 0];
%                 % dist = RSMPC_cost(x_sim, x_target);
%                 weights = [weights; dist/divider];
%             end
%         end
%         % Alternate direction for vertical edges
%         if mod(j, 2) == 1 % Odd columns: Down-to-up
%             if i > 1
%                 up_node = sub2ind([rows, cols], i - 1, j);
%                 s = [s; node];
%                 t = [t; up_node];
%                 dist = sqrt( (point2(t(end),1)- point2(s(end),1))^2 + (point2(t(end),2)- point2(s(end),2))^2 );
%                 % x_sim = [point2(t(end),1); point2(t(end),2); 0];
%                 % x_target = [point2(s(end),1); point2(s(end),2); 0];
%                 % dist = RSMPC_cost(x_sim, x_target);
%                 weights = [weights; dist/divider];
%             end
%         else % Even columns: Up-to-down
%             if i < rows
%                 down_node = sub2ind([rows, cols], i + 1, j);
%                 s = [s; node];
%                 t = [t; down_node];
%                 dist = sqrt( (point2(t(end),1)- point2(s(end),1))^2 + (point2(t(end),2)- point2(s(end),2))^2 );
%                 % x_sim = [point2(t(end),1); point2(t(end),2); 0];
%                 % x_target = [point2(s(end),1); point2(s(end),2); 0];
%                 % dist = RSMPC_cost(x_sim, x_target);
%                 weights = [weights; dist/divider];
%             end
%         end
%     end
% end
% 
% % % Create graph object
% % weights = ones(size(s,1), 1); % Default weights
% G = digraph(s, t, weights);
% 
% % Create x and y coordinates for each node
% [x, y] = meshgrid(1:cols, 1:rows);
% nodeCoordinates = [x(:), y(:)]; % Use negative y for correct orientation
% 
% % Plot the graph with specified node positions
% figure;
% p = plot(G, 'XData', nodeCoordinates(:,1), 'YData', nodeCoordinates(:,2), ...
%          'EdgeLabel', G.Edges.Weight, 'ArrowSize', 12);
% 
% title('Directed Grid Graph with Edge Weights and Directions');
% xlabel('X Coordinate');
% ylabel('Y Coordinate');
% axis equal;
% grid on;
% end
% 
