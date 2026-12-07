function out = Cost(nebr, VD, robindx, k, flag)
global DG;
global Density;
global PDG1
global PDG2
len = size(VD, 2);
H = 0;

turning_penalty_factor = 0.1; % Default turning penalty factor
indic = find(Density);
tempDensity  = zeros(size(Density));
if ~isempty(indic)
    for i = 1:min(2, length(indic))
        if VD(indic(i)).indx == k
            tempDensity(indic(i)) = Density(indic(i));

        % else 
        %     tempDensity(indic(i)) = Density(indic(i));
        end
    end
end

if nebr == robindx
    for i = 1:len
        if VD(i).indx == k  % Check if node i belongs to robot k's Voronoi region
            if ~isinf(VD(i).cost)  % Ensure the cost is finite
                H = H + VD(i).cost * tempDensity(i);  % Accumulate weighted cost
            end
        end
    end
else


    if k == 1
            PDG = PDG1; % Robot 1's PDG
        else
            PDG = PDG2; % Robot 2's PDG
        end
        
        [dist, path] = graphshortestpath(PDG, nebr, k); % Shortest path for the robot

    % [dist, path] = graphshortestpath(DG, nebr,k);
    % turning_penalty = computeTurningPenalty(path, VD, turning_penalty_factor, k);
    for i = 1:len
        if VD(i).indx == k
            if ~isinf(dist(i))
                % Compute turning penalty based on the path

                % Add turning penalty to the cost
                H = H + (dist(i) ) * tempDensity(i);
            end
        end
    end
end
out = H;
end