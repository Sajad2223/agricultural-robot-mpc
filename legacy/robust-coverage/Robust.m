close all
clear
clc


%%
data = load('point2.txt'); 

x_values = data(:,1);
y_values = data(:,2);

cost_values = zeros(size(x_values));


pool = gcp('nocreate');
if isempty(pool)
    pool = parpool;
end

parfor i = 1:length(x_values)-1
    x_sim = [x_values(i); y_values(i); 0];
    x_target = [x_values(i+1); y_values(i+1); 0];
    
    cost_values(i) = RSMPC_cost(x_sim, x_target);
    disp(i)
end


updated_data = [x_values, y_values, cost_values];

writematrix(updated_data, 'updated_file.txt', 'Delimiter', ' ');

disp('Updated file saved as updated_file.txt');