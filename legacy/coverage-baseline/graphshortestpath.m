function [distancesMatrix, paths] = graphshortestpath(PDG, nodeNumber,k)
global points
    % This function calculates the shortest distances and paths from the 
    % specified nodeNumber to all other nodes in the graph represented by
    % the sparse matrix DG (adjacency matrix).

    % Check if the input matrix is a digraph object
    % if ~issparse(DG)
    %     error('Input DG must be a sparse adjacency matrix.');
    % end
    
    % Create a digraph from the sparse matrix
    % G = digraph(DG);
    
    % Get the distances from nodeNumber to all other nodes
    distancesMatrix = distances(PDG, nodeNumber);
    
    % Initialize a cell array to store paths
    paths = cell(1, length(adjacency(PDG)));
    
    % Loop through each node to compute the path from nodeNumber to the node
    for i = 1:length(adjacency(PDG))
        [path, ~] = shortestpath(PDG, nodeNumber, i);
        if k==1
            path = path + 10;
        end
        paths{i} = path;  % Store the path in the cell array
    end
end

