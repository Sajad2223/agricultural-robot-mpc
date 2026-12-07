function out = Cost(nebr, VD, robindx, k)
global DG;
global Density;
len = size(VD, 2);
H = 0;

turning_penalty_factor = 0.1; % Default turning penalty factor


if nebr == robindx
    for i = 1:len
        if VD(i).indx == k  % Check if node i belongs to robot k's Voronoi region
            if ~isinf(VD(i).cost)  % Ensure the cost is finite
                H = H + VD(i).cost * Density(i);  % Accumulate weighted cost
            end
        end
    end
else
    [dist, path] = graphshortestpath(DG, nebr);
    turning_penalty = computeTurningPenalty(path, VD, turning_penalty_factor);
    for i = 1:len
        if VD(i).indx == k
            if ~isinf(dist(i))
                % Compute turning penalty based on the path
                
                
                % Add turning penalty to the cost
                H = H + (dist(i) + turning_penalty(i)) * Density(i);
            end
        end
    end
end
out = H;
end