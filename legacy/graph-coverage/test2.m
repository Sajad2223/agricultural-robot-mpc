plot_highlighted_cube(3, 3, 3, [1, 4, 7, 10, 13, 16, 19, 22, 25, 26, 27]);


function plot_highlighted_cube(n, m, w, path_nodes)
    % Generate the cube nodes
    [X, Y, Z] = meshgrid(1:n, 1:m, 1:w);
    nodes = [X(:), Y(:), Z(:)];
    
    % Plot all nodes
    figure;
    hold on;
    plot3(nodes(:,1), nodes(:,2), nodes(:,3), 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'b');
    
    % Connect nodes with light edges
    for i = 1:n
        for j = 1:m
            for k = 1:w
                % Current node
                curr_node = [i, j, k];
    
                % Connect to right neighbor
                if i < n
                    next_node = [i+1, j, k];
                    plot_edge(curr_node, next_node, 'c');
                end
    
                % Connect to left neighbor
                if i > 1
                    next_node = [i-1, j, k];
                    plot_edge(curr_node, next_node, 'c');
                end
                
                % Connect to front neighbor
                if j < m
                    next_node = [i, j+1, k];
                    plot_edge(curr_node, next_node, 'c');
                end
    
                % Connect to back neighbor
                if j > 1
                    next_node = [i, j-1, k];
                    plot_edge(curr_node, next_node, 'c');
                end
    
                % Connect to top neighbor
                if k < w
                    next_node = [i, j, k+1];
                    plot_edge(curr_node, next_node, 'c');
                end
    
                % Connect to bottom neighbor
                if k > 1
                    next_node = [i, j, k-1];
                    plot_edge(curr_node, next_node, 'c');
                end
            end
        end
    end
    
    % Highlight the specified path with a different color
    for p = 1:length(path_nodes)-1
        start_node = nodes(path_nodes(p), :);
        end_node = nodes(path_nodes(p+1), :);
        plot_edge(start_node, end_node, 'r', 2);
    end
    
    % Set axis properties
    grid on;
    axis equal;
    xlabel('X');
    ylabel('Y');
    zlabel('Z');
    title('Highlighted Cube Path');
    hold off;
end

function plot_edge(start_node, end_node, color, width)
    if nargin < 4
        width = 1; % Default line width
    end
    plot3([start_node(1), end_node(1)], ...
          [start_node(2), end_node(2)], ...
          [start_node(3), end_node(3)], ...
          'Color', color, 'LineWidth', width);
end