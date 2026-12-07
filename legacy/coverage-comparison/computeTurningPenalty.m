function turning_penalty = computeTurningPenalty(path, VD, turning_penalty_factor, robIdx)
    turning_penalty = [];
    num_nodes = length(path);
    load point2.txt
    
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
            % penalty = 0;
            if (current_node-prev_node) ~= (next_node-current_node)
                % penalty = 1;
                if (current_node-prev_node)==1
                    if (next_node-current_node == 20)
                        [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi/2], [point2(next_node,1); point2(next_node,2); 0], robIdx);

                    elseif (next_node-current_node == -20)
                         [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi/2], [point2(next_node,1); point2(next_node,2); pi], robIdx);
                    end
                end
                    
                if (current_node-prev_node)==-1
                    if (next_node-current_node == 20)
                        [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); -pi/2], [point2(next_node,1); point2(next_node,2); 0], robIdx);

                    elseif (next_node-current_node == -20)
                         [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 1.5*pi], [point2(next_node,1); point2(next_node,2); pi], robIdx);
                    end
                end

                if (current_node-prev_node)==20
                    if (next_node-current_node == 1)
                        [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 0], [point2(next_node,1); point2(next_node,2); pi/2], robIdx);

                    elseif (next_node-current_node == -1)
                         [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); 0], [point2(next_node,1); point2(next_node,2); -pi/2], robIdx);
                    end
                end

                if (current_node-prev_node)==-20
                    if (next_node-current_node == 1)
                        [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi], [point2(next_node,1); point2(next_node,2); pi/2], robIdx);

                    elseif (next_node-current_node == -1)
                         [dist,~,~] = MPC_mu_cost([point2(current_node,1); point2(current_node,2); pi], [point2(next_node,1); point2(next_node,2); 1.5*pi], robIdx);
                    end
                end

                
                turning_penalty_temp = turning_penalty_temp + dist;
            end
            
        end
        turning_penalty = [turning_penalty;turning_penalty_temp];
    end
end