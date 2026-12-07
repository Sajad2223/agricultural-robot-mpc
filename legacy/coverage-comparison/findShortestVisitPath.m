function bestPath = findShortestVisitPath(PDG, RobotPos, specifiedIndices)
    % Ensure RobotPos is not duplicated in specifiedIndices
    specifiedIndices = setdiff(specifiedIndices, RobotPos, 'stable');
    
    numNodes = length(specifiedIndices);
    distMatrix = inf(numNodes + 1); % Including RobotPos

    % Compute shortest path distances between RobotPos and specified nodes
    allNodes = [RobotPos, specifiedIndices];
    
    for i = 1:numNodes + 1
        for j = 1:numNodes + 1
            if i ~= j
                [~, dist] = shortestpath(PDG, allNodes(i), allNodes(j));
                distMatrix(i, j) = dist;
            end
        end
    end

    % Solve the TSP problem with RobotPos as the starting node
    bestSeq = tspSolver(distMatrix);
    bestPath = allNodes(bestSeq); % Convert back to original node indices
end

function bestSeq = tspSolver(distMatrix)
    numNodes = size(distMatrix, 1) - 1; % Excluding RobotPos from permutations
    permutations = perms(2:numNodes + 1); % Permute only the non-starting nodes
    minCost = inf;
    bestSeq = [];

    for i = 1:size(permutations, 1)
        seq = [1, permutations(i, :)]; % Fix RobotPos at the start
        cost = sum(diag(distMatrix(seq, [seq(2:end), seq(1)]))); % Compute path cost
        
        if cost < minCost
            minCost = cost;
            bestSeq = seq;
        end
    end
end