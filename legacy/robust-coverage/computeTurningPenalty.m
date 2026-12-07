function turning_penalty = computeTurningPenalty(path, VD, turning_penalty_factor)
    turning_penalty = [];
    num_nodes = length(path);
    
    if num_nodes < 3
        return; % No turning if there are less than 3 nodes in the path
    end
    turning_penalty_temp = 0;
    for i = 1:(num_nodes)
        turning_penalty_temp = 0;
        for j = 2:length(path{i})-1
            prev_node = path{i}(j-1);
            current_node = path{i}(j);
            next_node = path{i}(j+1);
            penalty = 0;
            if (current_node-prev_node) ~= (next_node-current_node)
                penalty = 1;
            end
            
            turning_penalty_temp = turning_penalty_temp + turning_penalty_factor * penalty;
        end
        turning_penalty = [turning_penalty;turning_penalty_temp];
    end
end