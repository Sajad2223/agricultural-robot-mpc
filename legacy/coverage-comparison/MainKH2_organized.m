%%=====================================================================%%
%  Multi-UGV Coverage Simulation (Refactored & Organized)
%
%  - Voronoi-based assignment over grid graph
%  - Optional muddy soil weights
%  - Optional moving obstacles (via edge weight inflation)
%  - MPC + mu-synthesis for continuous trajectories (MPC_mu_cost)
%
%  Assumes the following helper functions exist on path:
%  Cost, Showrobot, Voronoi, SDRE_Cont, SDRE_Cont2, SDRE_Cont3, ...
%  MPC_mu_cost, plot_highlighted_cube
%%=====================================================================%%

clc;
clearvars;
close all;

%%---------------------------------------------------------------------%%
%  GLOBALS (used by some external functions)
%%---------------------------------------------------------------------%%
global Density map row col DG1 DG2 points PDG1 PDG2;

%%---------------------------------------------------------------------%%
%  PATHS AND OUTPUT FOLDERS
%%---------------------------------------------------------------------%%
outputDir = '/Users/sajadahmadi/Library/CloudStorage/OneDrive-ClemsonUniversity/Documents/Multi_Agent/figures';
% outputDir = 'C:\Users\sahmadi\OneDrive - Clemson University\Documents\Multi_Agent\figures';

%%---------------------------------------------------------------------%%
%  SIMULATION PARAMETERS
%%---------------------------------------------------------------------%%
maxIter       = 100;
iter          = 1;
StopCnt       = 1; %#ok<NASGU> % (not currently used)
HtotalOld     = 1e6;
HtotalNew     = 0;
deltah        = 0.5;

nNodes        = 480;    % Number of nodes in graph
rows          = 20;     % grid rows
cols          = 24;     % grid cols
row           = rows;   % expose to global
col           = cols;

% Robot initial locations (node indices)
P_rob         = [61 420];    % two robots
numRobot      = numel(P_rob);

% Targets (specifiedIndices) and their nominal values
specifiedIndices = [203 137 342 346 348 131 397 313 276 275 55 53 67 168 431];
specifiedValues  = 100 * ones(size(specifiedIndices));   % uniform value

% Density arrays
Density        = zeros(1, nNodes);   % “active” density used by coverage logic
Density2       = zeros(1, nNodes);   % base density map
Density2(specifiedIndices) = specifiedValues;

visited_nodes  = [];  % will store visited targets

% Storage for per-robot target candidates
nonzero_values  = cell(1, numRobot);
nonzero_indices = cell(1, numRobot);
current_index   = ones(1, numRobot);

%%---------------------------------------------------------------------%%
%  COLORS
%%---------------------------------------------------------------------%%
% Robot colors (Voronoi, trajectories)
Robot_color = zeros(4,3);
Robot_color(1,:) = [1     0     0    ];  % red
Robot_color(2,:) = [0     1     0    ];  % green
Robot_color(3,:) = [0     0     1    ];  % blue
Robot_color(4,:) = [1   0.647   0    ];  % orange

% Obstacle color(s)
obstacle_color = [1 0.64 0];           % yellowish

% Muddy soil color gradient
muddy_light = [0.647, 0.322, 0.176];   % dry
muddy_dark  = [0.325, 0.204, 0.137];   % wet
muddy_gradient = [ linspace(muddy_light(1), muddy_dark(1), 100)', ...
                   linspace(muddy_light(2), muddy_dark(2), 100)', ...
                   linspace(muddy_light(3), muddy_dark(3), 100)'];

%%---------------------------------------------------------------------%%
%  MAP AND GRAPH LOADING
%%---------------------------------------------------------------------%%
inputfile = 'Big_ARG.jpg';
load('AGR14.mat');  % (DG1, DG2, etc if needed inside)

% Pre-built digraphs
load('PDG1.mat', 'PDG1');
load('PDG2.mat', 'PDG2');
% PDG1 = digraph(PDG1);
% PDG2 = digraph(PDG2);

DG1  = adjacency(PDG1);
DG2  = adjacency(PDG2);

map  = imread(inputfile);

% Node pixel locations
load points2.txt    % points2: [x y] per node
fid   = fopen('points2.txt');
C     = textscan(fid, '%d %d');
fclose(fid);
ptempx = C{1};
ptempy = C{2};
points = [ptempx, ptempy];

%%---------------------------------------------------------------------%%
%  OBSTACLE PATHS (OPTIONAL)
%%---------------------------------------------------------------------%%
% Currently disabled; keep obstacle_moves = [] to ignore dynamic obstacles.
% To enable, define cell array of node indices for each obstacle.
obstacle_moves   = {};  % {} or [] both mean “no obstacles”
numObstacles     = numel(obstacle_moves);

highWeight       = inf;  % base inflated weight
decayFactor      = 5;    % decaying factor for “look-ahead” edges
N_obstacle       = 3;    % how many future edges to penalize
obstacle_edge_numbers = ones(size(obstacle_moves));   % per-obstacle pointer

% Obstacle activation times (per obstacle index)
suddenOffsets    = [5 34 45 30 12 0];  % used later if you re-enable obstacles

%%---------------------------------------------------------------------%%
%  MUDDY SOIL (OPTIONAL)
%%---------------------------------------------------------------------%%
Muddy_mode = 0;      % set 1 to activate

% Soil edges [from, to]
Soil = [
     6,  7;
     6, 26;
    26, 46;
    46, 66;
   264, 265;
   284, 285;
   343, 344;
   344, 345;
   273, 274;
    57,  58;
    58,  59;
    78,  79;
   153, 173;
   202, 222;
   222, 242;
   217, 237;
   237, 257;
   257, 277;
   217, 218;
];

Soil_weight = [100, 80, 70, 50, 150, 120, 60, 70, 90, 110, 80, 70, 40, 50, 70, 60, 50, 90, 130];
weight_norm = (Soil_weight - min(Soil_weight)) / ...
              (max(Soil_weight) - min(Soil_weight)) * 99 + 1;

% Pre-plot for soil viz
mh3 = figure(3); imshow(map); hold on;
plotTargetsOnMap(points, specifiedIndices);

mh  = figure(4); imshow(map); hold on;
plotTargetsOnMap(points, specifiedIndices);

% Apply soil weights if enabled
if Muddy_mode
    PDG1 = applyMuddySoil(PDG1, Soil, Soil_weight, weight_norm, muddy_gradient, mh3, mh);
    PDG2 = applyMuddySoil(PDG2, Soil, Soil_weight, weight_norm, muddy_gradient, mh3, mh);
end

% Store default weights for reset inside loop
Default_weight1 = PDG1.Edges.Weight;
Default_weight2 = PDG2.Edges.Weight;

DG1 = adjacency(PDG1);
DG2 = adjacency(PDG2);

OrgMat1 = full(DG1); %#ok<NASGU>
OrgMat2 = full(DG2); %#ok<NASGU>

%%---------------------------------------------------------------------%%
%  MAIN COVERAGE LOOP
%%---------------------------------------------------------------------%%
Hiter       = [];
mh2         = figure(2); imshow(map); hold on;
RobotPos    = P_rob;
MoveHistory = RobotPos;
Rob_Cost    = [];

while iter < maxIter

    % Reset graph weights for each robot at each iteration
    PDG1.Edges.Weight = Default_weight1;
    PDG2.Edges.Weight = Default_weight2;

    %------------------------------------------------------------------%
    %  Update graph weights due to dynamic obstacles (if any)
    %------------------------------------------------------------------%
    if ~isempty(obstacle_moves)
        [PDG1, obstacle_edge_numbers] = ...
            updateObstaclesForRobot(PDG1, obstacle_moves, obstacle_edge_numbers, ...
                                    iter, suddenOffsets, highWeight, decayFactor, N_obstacle);
        DG1 = adjacency(PDG1);

        [PDG2, obstacle_edge_numbers] = ...
            updateObstaclesForRobot(PDG2, obstacle_moves, obstacle_edge_numbers, ...
                                    iter, suddenOffsets, highWeight, decayFactor, N_obstacle);
        DG2 = adjacency(PDG2);
    end

    %------------------------------------------------------------------%
    %  Check global cost convergence
    %------------------------------------------------------------------%
    finishflag = 1;
    if abs(HtotalNew - HtotalOld) > deltah
        HtotalOld = HtotalNew;
        finishflag = 0;
    end
    if finishflag == 1
        break;
    end

    %------------------------------------------------------------------%
    %  Update robot positions for this iteration
    %------------------------------------------------------------------%
    if iter < 2
        NextRobotPos = RobotPos;
    else
        RobotPos     = NextRobotPos;
    end

    Showrobot(RobotPos, numRobot, Robot_color, mh2);

    %------------------------------------------------------------------%
    %  Shortest paths from each robot to its *current* assigned target
    %------------------------------------------------------------------%
    Dist = zeros(numRobot, nNodes);
    Path = struct('p', cell(numRobot,1));

    for r = 1:numRobot
        if r == 1
            PDG = PDG1;
        else
            PDG = PDG2;
        end
        % NOTE: here you used graphshortestpath(PDG, RobotPos(r), specifiedIndices(r))
        % If you actually want distances to all nodes, you may switch to:
        %   dist = distances(PDG, RobotPos(r));
        % For now, keep your original behaviour for minimal change:
        [dist_r, path_r] = graphshortestpath(PDG, RobotPos(r), specifiedIndices(r)); %#ok<*DGRPH>
        Dist(r, :)       = dist_r;
        Path(r).p        = path_r;
    end

    %------------------------------------------------------------------%
    %  Voronoi assignment over graph nodes (closest robot in Dist)
    %------------------------------------------------------------------%
    VOR = struct('indx', cell(1,nNodes), 'cost', cell(1,nNodes));
    for iNode = 1:nNodes
        d = Dist(:, iNode);
        [val, idxMin] = min(d); %#ok<ASGLU>
        VOR(iNode).indx = idxMin;
        VOR(iNode).cost = val;
    end

    %------------------------------------------------------------------%
    %  First pass: compute HRob and seed Density at iter == 1
    %------------------------------------------------------------------%
    indx_values = [VOR.indx];

    for r = 1:numRobot
        robNode = RobotPos(r);
        HRob(r) = Cost(robNode, VOR, robNode, r, 0); %#ok<SAGROW>

        if HRob(r) == 0
            % all nodes in Voronoi region for robot r
            robot_nodes = find(indx_values == r);
            robot_density_base = Density2(robot_nodes);

            % keep only nonzero-density nodes
            nz_idx   = robot_nodes(robot_density_base > 0);
            nz_vals  = robot_density_base(robot_density_base > 0);

            % compute graph distance from robot to each candidate
            if r == 1
                PDG = PDG1;
            else
                PDG = PDG2;
            end

            d_to_targets = distances(PDG, robNode, nz_idx);

            % penalize already visited nodes
            maskVisited = ismember(nz_idx, visited_nodes);
            d_to_targets(maskVisited) = d_to_targets(maskVisited) + 1e6;

            % sort by distance
            [~, sortIdx] = sort(d_to_targets, 'ascend');
            nz_idx  = nz_idx(sortIdx);
            nz_vals = nz_vals(sortIdx);

            % small penalty on visited ones to keep them last
            maskVisited = ismember(nz_idx, visited_nodes);
            nz_vals(maskVisited) = nz_vals(maskVisited) + 1e6;

            nonzero_indices{r} = nz_idx;
            nonzero_values{r}  = nz_vals;

            if all(nonzero_values{r} > 1e6)
                continue;
            end
        end

        if ~isempty(nonzero_values{r}) && iter == 1
            Density(nonzero_indices{r}(1)) = nonzero_values{r}(1);
            visited_nodes = [visited_nodes; nonzero_indices{r}(1)];
        end
    end

    %------------------------------------------------------------------%
    %  Second pass: update Density for robots whose HRob == 0
    %------------------------------------------------------------------%
    HRob = zeros(1, numRobot);
    for r = 1:numRobot
        robNode = RobotPos(r);
        HRob(r) = Cost(robNode, VOR, robNode, r, 0);

        if HRob(r) == 0 && ~isempty(nonzero_values{r})
            % remove already covered nodes for this robot
            robot_nodes  = find(indx_values == r);
            robot_density = Density(robot_nodes);
            nz_indices_local = robot_nodes(robot_density > 0);
            Density(nz_indices_local) = 0;

            % activate next candidate for this robot
            next_index  = nonzero_indices{r}(1);
            next_value  = nonzero_values{r}(1);
            Density(next_index) = next_value;
            visited_nodes = [visited_nodes; next_index];
        end
    end

    %------------------------------------------------------------------%
    %  Compute cost for all robots and neighbors; choose next positions
    %------------------------------------------------------------------%
    Rob_Cost = [Rob_Cost; HRob];     %#ok<AGROW>

    % cost at current positions
    HRob = zeros(1,numRobot);
    for r = 1:numRobot
        robNode = RobotPos(r);
        HRob(r) = Cost(robNode, VOR, robNode, r, 0);
    end

    % cost at neighbor nodes
    Hngbr = struct('h', cell(1,numRobot));
    for r = 1:numRobot
        robNode = RobotPos(r);

        if numRobot == 1
            OrgMat = full(adjacency(PDG1));
        else
            OrgMat = full(adjacency(PDG2));
        end

        neighbors = find(OrgMat(robNode,:) > 0);
        Htmp      = zeros(size(neighbors));

        for p = 1:numel(neighbors)
            nebrNode = neighbors(p);
            Htmp(p)  = Cost(nebrNode, VOR, robNode, r, 1);
        end
        Hngbr(r).h = Htmp;
    end

    % select best neighbor for each robot
    NextRobotPos = RobotPos;
    for r = 1:numRobot
        robNode = RobotPos(r);
        temph   = Hngbr(r).h;
        [val, idxMin] = min(temph); %#ok<ASGLU>

        if numRobot == 1
            OrgMat = full(adjacency(PDG1));
        else
            OrgMat = full(adjacency(PDG2));
        end
        neighbors = find(OrgMat(robNode,:) > 0);

        if val < HRob(r)
            NextRobotPos(r) = neighbors(idxMin);
        end
    end

    % update global cost
    HtotalNew = sum(HRob);
    Hiter(iter) = HtotalNew;

    % update history
    iter = iter + 1;
    MoveHistory(iter,:) = NextRobotPos;

    % draw discrete move (2D grid)
    SDRE_Cont(MoveHistory(end-1:end,:), numRobot, Robot_color, mh3, 1, VOR, 0);

    % draw moving obstacles if enabled
    if ~isempty(obstacle_moves)
        SDRE_Cont3(obstacle_moves, numObstacles, obstacle_color, mh3, ...
                   iter, VOR, 0);
    end

end  % while

%%---------------------------------------------------------------------%%
%  CONTINUOUS TRAJECTORY RECONSTRUCTION (MPC_mu_cost)
%%---------------------------------------------------------------------%%
% Here we reconstruct xlog{r} and ulog{r} for each robot using MoveHistory.

num_nodes = nNodes;
xlog = cell(numRobot, 1);
ulog = cell(numRobot, 1);
idxLog = cell(numRobot, 1);
j_log  = cell(numRobot, 1);

% extend last node for some extra steps
MoveHistory = [MoveHistory; repmat(MoveHistory(end,:), 10, 1)];

angles  = [0, pi/2, pi, 1.5*pi, -pi/2, -pi]; % quantized headings

% --- Robot 1 initial step ---
prev_node       = MoveHistory(1,1);
x0              = [points(prev_node,1)/10; points(prev_node,2)/10; pi/2];
xlog{1}         = x0.';
current_node    = MoveHistory(2,1);
[~, tmpx, tmpu] = MPC_mu_cost(x0, ...
                   [points(current_node,1)/10; points(current_node,2)/10; pi/2], ...
                   1, 0);
xlog{1} = [xlog{1}; tmpx];
ulog{1} = [ulog{1}; tmpu];

% --- Robot 2 initial step ---
prev_node       = MoveHistory(1,2);
x0              = [points(prev_node,1)/10; points(prev_node,2)/10; -pi/2];
xlog{2}         = x0.';
current_node    = MoveHistory(2,2);
[~, tmpx, tmpu] = MPC_mu_cost(x0, ...
                   [points(current_node,1)/10; points(current_node,2)/10; -pi/2], ...
                   2, 0);
xlog{2} = [xlog{2}; tmpx];
ulog{2} = [ulog{2}; tmpu];

% --- Build full trajectory for each robot ---
for r = 1:numRobot
    for j = 2:size(MoveHistory,1)-1
        % log index for mapping from discrete step to continuous time
        j_log{r}  = [j_log{r}; size(xlog{r},1), j]; %#ok<AGROW>
        idxLog{r} = [idxLog{r}; size(xlog{r},1)];   %#ok<AGROW>

        prev_node    = MoveHistory(j-1, r);
        current_node = MoveHistory(j,   r);
        next_node    = MoveHistory(j+1, r);

        if current_node == prev_node
            break;
        end

        % handle turning or straight moves
        [xlog{r}, ulog{r}] = ...
            propagateOneStepMPC(points, angles, r, prev_node, current_node, ...
                                next_node, xlog{r}, ulog{r});
    end
end

%%---------------------------------------------------------------------%%
%  COST POST-PROCESSING: ROBOT COSTS & COVERAGE COST
%%---------------------------------------------------------------------%%
% Adjust Rob_Cost so that zeros inherit next non-zero cost
for iR = 1:size(Rob_Cost, 2)
    for k = 1:size(Rob_Cost, 1)-1
        if Rob_Cost(k, iR) == 0
            Rob_Cost(1:k, iR) = Rob_Cost(1:k, iR) + ...
                                Rob_Cost(k+1, iR) * ones(size(Rob_Cost(1:k, iR)));
        end
    end
end

% Penalize intervals with obstacles (if any)
if ~isempty(obstacle_moves)
    penalty = [5e6 2.7e6 4e6 1e6 2e6];  % user-chosen
    suddens = [5 34 45 30 12 0];        % offsets (given)
    for iObs = 1:min(numel(obstacle_moves), numel(penalty))
        if iObs == 1 || iObs == 2
            idxLast = find(Rob_Cost(:,1) ~= 0, 1, 'last');
            Rob_Cost(suddens(iObs):idxLast,1) = Rob_Cost(suddens(iObs):idxLast,1) + ...
                                                penalty(iObs)*ones(idxLast-suddens(iObs)+1,1);
        else
            idxLast = find(Rob_Cost(:,2) ~= 0, 1, 'last');
            Rob_Cost(suddens(iObs):idxLast,2) = Rob_Cost(suddens(iObs):idxLast,2) + ...
                                                penalty(iObs)*ones(idxLast-suddens(iObs)+1,1);
        end
    end
end

% Coverage cost vs time from idxLog + Rob_Cost
Tsample = 0.2;
K       = numel(idxLog);
Tlen    = max(cellfun(@(v) v(end), idxLog));  % last continuous time index
Coverage_cost = zeros(Tlen,1);

Rob_Cost = [Rob_Cost; zeros(100,2)];  % pad for safety

for k = 1:K
    ik   = idxLog{k};
    prev = 0;
    for j = 2:length(ik)
        curr = ik(j);
        ck   = Rob_Cost(j,k);
        Coverage_cost(prev+1:curr) = Coverage_cost(prev+1:curr) + ck;
        prev = curr;
    end
end

t = (0:Tsample:(numel(Coverage_cost)-1)*Tsample).';
x_lim = 2800;

figure;
plot(t, Coverage_cost, 'LineWidth', 1.2);
xlabel('$t$ (s)', 'Interpreter','latex');
ylabel('$\mathcal{H}$', 'Interpreter','latex');
xlim([0, x_lim]);

%%---------------------------------------------------------------------%%
%  TRAJECTORIES ON MAP + CONTROL/STATE PLOTS
%%---------------------------------------------------------------------%%
mh10 = figure;
imshow(map); hold on;
axis on; set(gca, 'XAxisLocation', 'top');

ax = gca;
ax.XTickLabel = ax.XTick / 10;
ax.YTickLabel = ax.YTick / 10;

% robot trajectories on image
out = cell(1,numRobot);
for r = 1:numRobot
    out{r} = plot(xlog{r}(:,1)*10, xlog{r}(:,2)*10, ...
                  'Color', Robot_color(r,:), 'LineWidth', 2);
end
plotTargetsOnMap(points, specifiedIndices);

% simple legend (no obstacles)
if isempty(obstacle_moves)
    lgd = legend([out{1}, out{2}], "Robot 1", "Robot 2", ...
                 'NumColumns', 2, 'Location', 'southeast', 'FontSize', 10); %#ok<NASGU>
end

% Control plots for each robot (v, omega)
plotControlsForRobot(ulog{1}, Robot_color(1,:), x_lim, 'Robot 1');
plotControlsForRobot(ulog{2}, Robot_color(2,:), x_lim, 'Robot 2', true); % overlay

% State plots (x,y,theta) for each robot
plotStatesForRobot(xlog{1}, Robot_color(1,:), x_lim, 'Robot 1');
plotStatesForRobot(xlog{2}, Robot_color(2,:), x_lim, 'Robot 2', true);

%%---------------------------------------------------------------------%%
%  GRID-BASED 3D “CUBE” TRAJECTORY PLOT
%%---------------------------------------------------------------------%%
mh4 = figure;
[e1, e2] = ind2sub([rows, cols], MoveHistory(:,1));
path1    = [e1, e2, (1:size(MoveHistory,1))'];
out1     = plot_highlighted_cube(rows, cols, size(MoveHistory,1), path1, mh4, Robot_color(1,:));

[e1, e2] = ind2sub([rows, cols], MoveHistory(:,2));
path2    = [e1, e2, (1:size(MoveHistory,1))'];
out2     = plot_highlighted_cube(rows, cols, size(MoveHistory,1), path2, mh4, Robot_color(2,:));

legend([out1, out2], "UGV 1", "UGV 2");

%%=====================================================================%%
%  LOCAL HELPER FUNCTIONS
%%=====================================================================%%

function plotTargetsOnMap(points, specifiedIndices)
    for i = 1:numel(specifiedIndices)
        x = double(points(specifiedIndices(i),1));
        y = double(points(specifiedIndices(i),2));
        plot(x, y, 'o', 'MarkerSize', 8, ...
             'MarkerFaceColor', 'black', 'Color', 'black');
    end
end

function PDG = applyMuddySoil(PDG, Soil, Soil_weight, weight_norm, muddy_gradient, fig1, fig2)
    figure(fig1); hold on;
    figure(fig2); hold on;

    for p = 1:length(Soil_weight)
        currentEdge = Soil(p, :);

        edgeIndex = findEdgeIndexUndirected(PDG, currentEdge(1), currentEdge(2));
        if ~isempty(edgeIndex)
            PDG.Edges.Weight(edgeIndex) = PDG.Edges.Weight(edgeIndex) + Soil_weight(p);
        end

        % Color based on weight
        gradient_index = round(weight_norm(p));
        edge_color     = muddy_gradient(gradient_index, :);

        SDRE_Cont2(Soil(p, :), 1, edge_color, fig1, 1);
        SDRE_Cont2(Soil(p, :), 1, edge_color, fig2, 1);
    end
end

function idx = findEdgeIndexUndirected(PDG, n1, n2)
    idx = find(PDG.Edges.EndNodes(:,1) == n1 & PDG.Edges.EndNodes(:,2) == n2);
    if isempty(idx)
        idx = find(PDG.Edges.EndNodes(:,1) == n2 & PDG.Edges.EndNodes(:,2) == n1);
    end
end

function [PDG, obstacle_edge_numbers] = updateObstaclesForRobot( ...
        PDG, obstacle_moves, obstacle_edge_numbers, iter, suddenOffsets, ...
        highWeight, decayFactor, N_obstacle)

    if isempty(obstacle_moves)
        return;
    end

    weights = PDG.Edges.Weight;

    for obsIdx = 1:numel(obstacle_moves)
        sudden = 0;
        if obsIdx <= numel(suddenOffsets)
            sudden = suddenOffsets(obsIdx);
        end

        if iter <= sudden
            continue;
        end

        obstacle_move = obstacle_moves{obsIdx};
        if isempty(obstacle_move)
            continue;
        end

        obstaclePath = [obstacle_move(1:end-1)', obstacle_move(2:end)'];

        if obstacle_edge_numbers(obsIdx) > size(obstaclePath,1)
            obstacle_edge_numbers(obsIdx) = size(obstaclePath,1);
            continue;
        end

        % current edge
        currentEdge = obstaclePath(obstacle_edge_numbers(obsIdx), :);
        edgeIndex = findEdgeIndexUndirected(PDG, currentEdge(1), currentEdge(2));
        if ~isempty(edgeIndex)
            weights(edgeIndex) = highWeight;
        end

        % future edges with decaying penalty
        for n = 1:N_obstacle
            nextEdgeIdx = obstacle_edge_numbers(obsIdx) + n;
            if nextEdgeIdx <= size(obstaclePath,1)
                nextEdge = obstaclePath(nextEdgeIdx, :);
                edgeIndex = findEdgeIndexUndirected(PDG, nextEdge(1), nextEdge(2));
                if ~isempty(edgeIndex)
                    weights(edgeIndex) = weights(edgeIndex) + highWeight/(decayFactor^n);
                end
            end
        end

        obstacle_edge_numbers(obsIdx) = obstacle_edge_numbers(obsIdx) + 1;
    end

    PDG.Edges.Weight = weights;
end

function [xlog_r, ulog_r] = propagateOneStepMPC(points, angles, robotId, prev_node, current_node, next_node, xlog_r, ulog_r)
    % Single step of continuous trajectory from discrete MoveHistory triple
    %
    % xlog_r(end,:) is current state; we align heading from that and
    % then call MPC_mu_cost.

    % difference pattern in grid index
    d1 = current_node - prev_node;
    d2 = next_node    - current_node;

    % use last heading and quantize to nearest
    lastTheta = xlog_r(end,3);
    [~, idxAng] = min(abs(angles - lastTheta));
    theta_q = angles(idxAng);

    % if turn needed, rotate-in-place
    if d1 ~= d2
        [xlog_r, ulog_r] = doTurnSegment(points, current_node, d1, d2, ...
                                         theta_q, robotId, xlog_r, ulog_r);
        % re-quantize heading
        lastTheta = xlog_r(end,3);
        [~, idxAng] = min(abs(angles - lastTheta));
        theta_q = angles(idxAng);
    end

    % final segment from current_node -> next_node
    x0   = xlog_r(end,:).';
    goal = [points(next_node,1)/10; points(next_node,2)/10; theta_q];

    % “terminalReached” flag = 1 if current_node == next_node, else 0
    isTerminal = (current_node == next_node);
    [~, tmpx, tmpu] = MPC_mu_cost(x0, goal, robotId, isTerminal);

    xlog_r = [xlog_r; tmpx];
    ulog_r = [ulog_r; tmpu];
end

function [xlog_r, ulog_r] = doTurnSegment(points, current_node, d1, d2, ...
                                          theta_q, robotId, xlog_r, ulog_r)
    % Minimal version: rotate to a heading consistent with d2.

    % infer desired heading from d2
    if d2 == 1
        theta_des = pi/2;
    elseif d2 == -1
        theta_des = 1.5*pi;
    elseif d2 == 20
        theta_des = 0;
    elseif d2 == -20
        theta_des = pi;
    else
        theta_des = theta_q;  % fallback
    end

    x0   = xlog_r(end,:).';
    goal = [points(current_node,1)/10; points(current_node,2)/10; theta_des];

    [~, tmpx, tmpu] = MPC_mu_cost(x0, goal, robotId, 0);
    xlog_r = [xlog_r; tmpx];
    ulog_r = [ulog_r; tmpu];
end

function plotControlsForRobot(ulog_r, color, x_lim, labelStr, overlay)
    if nargin < 5
        overlay = false;
    end
    T   = 0.2;
    N   = size(ulog_r,1);
    t   = (0:N-1)' * T;
    lw  = 1.2;
    fs  = 12;

    persistent control_fig
    if isempty(control_fig) || ~isvalid(control_fig) || ~overlay
        control_fig = figure; clf;
    else
        figure(control_fig);
    end

    % v
    subplot(2,1,1); hold on;
    plot(t, ulog_r(:,1), 'Color', color, 'LineWidth', lw);
    xlim([0 x_lim]);
    ylabel('$v(t)$ [m/s]', 'Interpreter','latex', 'FontSize', fs);
    grid on;
    xticklabels({});

    % omega
    subplot(2,1,2); hold on;
    plot(t, ulog_r(:,2), 'Color', color, 'LineWidth', lw);
    xlim([0 x_lim]);
    ylabel('$\omega(t)$ [rad/s]', 'Interpreter','latex', 'FontSize', fs);
    xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', fs);
    grid on;

    legend(labelStr, 'Location','best');
end

function plotStatesForRobot(xlog_r, color, x_lim, labelStr, overlay)
    if nargin < 5
        overlay = false;
    end
    T   = 0.2;
    N   = size(xlog_r,1);
    t   = (0:N-1)' * T;
    lw  = 1.2;
    fs  = 12;

    persistent state_fig
    if isempty(state_fig) || ~isvalid(state_fig) || ~overlay
        state_fig = figure; clf;
    else
        figure(state_fig);
    end

    % x
    subplot(3,1,1); hold on;
    plot(t, xlog_r(:,1), 'Color', color, 'LineWidth', lw);
    xlim([0 x_lim]);
    ylabel('$x(t)$ [m]', 'Interpreter','latex', 'FontSize', fs);
    grid on;
    xticklabels({});

    % y
    subplot(3,1,2); hold on;
    plot(t, xlog_r(:,2), 'Color', color, 'LineWidth', lw);
    xlim([0 x_lim]);
    ylabel('$y(t)$ [m]', 'Interpreter','latex', 'FontSize', fs);
    grid on;
    xticklabels({});

    % theta
    subplot(3,1,3); hold on;
    plot(t, xlog_r(:,3), 'Color', color, 'LineWidth', lw);
    xlim([0 x_lim]);
    ylabel('$\theta(t)$ [rad]', 'Interpreter','latex', 'FontSize', fs);
    xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', fs);
    grid on;

    legend(labelStr, 'Location','best');
end
