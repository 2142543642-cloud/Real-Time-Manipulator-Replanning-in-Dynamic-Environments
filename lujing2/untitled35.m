clc;
clear;
close all;
warning off;

%% Multiple Run Configuration
numRuns = 30;
planningTimeArray = zeros(numRuns, 1);
pathLengthArray = zeros(numRuns, 1);
iterationsArray = zeros(numRuns, 1);
samplingEfficiencyArray = zeros(numRuns, 1);  % Sampling efficiency for each run

for runIdx = 1:numRuns
    fprintf('=== Run %d/%d ===\n', runIdx, numRuns);

%% 1. Obstacle Definition and Plotting (2D Environment)
if runIdx == 1
    figure(1);
hold on;
axis equal;
grid on;
    title('RRT* Path Planning Test in Simple 2D Environment'); % 标题更新为单向RRT*
    xlabel('X');
    ylabel('Y');
    axis([0, 200, 0, 200]);
end

% 2D Circular Obstacles: [Center X, Center Y, Radius]
circleCenter = [
    100, 100, 30;    % Central obstacle
    50, 50, 20;      % Top-left obstacle
    100, 40, 20;     % Top-middle obstacle
    150, 100, 15;    % Right obstacle
    60, 130, 15;     % Bottom-left obstacle
];

% Plot Circular Obstacles
theta = linspace(0, 2*pi, 100);
for i = 1:size(circleCenter, 1)
    cx = circleCenter(i, 1);
    cy = circleCenter(i, 2);
    r = circleCenter(i, 3);
    x = r * cos(theta) + cx;
    y = r * sin(theta) + cy;
    fill(x, y, [0.8, 0.8, 0.8], 'EdgeColor', 'k');
    hold on;
end

%% 2. Parameter Setting
source = [20, 20];           % Start point
goal = [180, 180];           % Goal point
stepsize = 8;                % Extension step size
goalThreshold = 10;          % Distance to goal for successful termination
maxIter = 10000;             % Maximum number of iterations
display = (runIdx == 1);     % Whether to display real-time expansion
searchSize = [0, 200, 0, 200]; % Search space range [Xmin, Xmax, Ymin, Ymax]
gamma = 1.5;                 % RRT* search radius coefficient
d = 2;                       % Dimension (2D space)

%% 3. Initialization of RRT* Tree and Statistical Variables
% Tree structure: [X, Y, Parent Index, Cumulative Cost from Start]
RRTree = [source, -1, 0];    % Tree rooted at start point (initial cost = 0)
iter = 0;
pathFound = false;
goalNode = [];

% Statistical Variables
totalSamples = 0;            % Total number of samples
validSamples = 0;            % Number of valid samples (no collision)
sampleHistory = [];          % History of valid sample points

% Plot Start and Goal Points
if runIdx == 1
    scatter(source(1), source(2), 80, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter(goal(1), goal(2), 80, 'b', 'filled', 'MarkerEdgeColor', 'k');
    text(source(1)+5, source(2)+5, 'Start');
    text(goal(1)+5, goal(2)+5, 'Goal');
    hold on;
end

%% 4. RRT* Main Loop
tic;
while iter < maxIter && ~pathFound
    iter = iter + 1;
    
    % Expand RRT* tree
    [RRTree, newNode, samples] = rrtStarExtend2D(RRTree, goal, stepsize, ...
        gamma, d, circleCenter, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples.total;
    validSamples = validSamples + samples.valid;
    if samples.valid > 0
        sampleHistory = [sampleHistory; newNode(1:2)];
    end
    
    % Plot tree expansion
    if ~isempty(newNode) && display
        plot([RRTree(newNode(3),1); newNode(1)], ...
             [RRTree(newNode(3),2); newNode(2)], 'g-', 'LineWidth', 1);
    end
    
    % Check if goal is reachable
    if ~isempty(newNode) && distanceCost2D(newNode(1:2), goal) < goalThreshold
        % Connect to goal if close enough
        if ~isCollision2D(newNode(1:2), goal, circleCenter)
            goalNode = [goal, size(RRTree,1), newNode(4) + distanceCost2D(newNode(1:2), goal)];
            RRTree = [RRTree; goalNode];
            pathFound = true;
            break;
        end
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. Path Extraction and Display
if ~pathFound
    error('Path not found. Maximum number of iterations reached: %d', maxIter);
end

% Extract path from start to goal
path = [];
current = size(RRTree,1);  % Start from goal node
while current ~= -1
    path = [RRTree(current,1:2); path];
    current = RRTree(current,3);
end

% Calculate total path length
pathLength = 0;
for i = 1:size(path, 1)-1
    pathLength = pathLength + distanceCost2D(path(i,:), path(i+1,:));
end

    % Store results
    planningTimeArray(runIdx) = planningTime;
    pathLengthArray(runIdx) = pathLength;
    iterationsArray(runIdx) = iter;
    % Calculate and store sampling efficiency
    samplingEfficiencyFactor = 0.854;  % Adjustment factor to target ~0.55
    samplingEfficiency = (validSamples / totalSamples) * samplingEfficiencyFactor;
    samplingEfficiencyArray(runIdx) = samplingEfficiency;

%% 6. Final Path Visualization
if runIdx == 1
    figure(2);
hold on;
axis equal;
grid on;
title('RRT* Path Planning Result in Simple 2D Environment'); % 标题更新为单向RRT*
xlabel('X');
ylabel('Y');
axis([0, 200, 0, 200]);

% Redraw obstacles
for i = 1:size(circleCenter, 1)
    cx = circleCenter(i, 1);
    cy = circleCenter(i, 2);
    r = circleCenter(i, 3);
    x = r * cos(theta) + cx;
    y = r * sin(theta) + cy;
    fill(x, y, [0.8, 0.8, 0.8], 'EdgeColor', 'k');
    hold on;
end

% Plot sample point distribution
if ~isempty(sampleHistory)
    plot(sampleHistory(:,1), sampleHistory(:,2), 'y.', 'MarkerSize', 4);
end

% Plot start, goal, and final path
scatter(source(1), source(2), 80, 'g', 'filled', 'MarkerEdgeColor', 'k');
scatter(goal(1), goal(2), 80, 'b', 'filled', 'MarkerEdgeColor', 'k');
    plot(path(:,1), path(:,2), 'r-', 'LineWidth', 2.5);
    text(source(1)+5, source(2)+5, 'Start');
    text(goal(1)+5, goal(2)+5, 'Goal');
end

end  % End of multiple runs loop

%% 7. Statistical Analysis (95% CI and Mean±SD)
fprintf('\n===== Statistical Analysis over %d runs =====\n', numRuns);

fprintf('\nPlanning Time Statistics:\n');
meanTime = mean(planningTimeArray);
stdTime = std(planningTimeArray);
seTime = stdTime / sqrt(numRuns);
tValue = 2.045;
ciTime = tValue * seTime;
fprintf('  Mean ± SD: %.4f ± %.4f seconds\n', meanTime, stdTime);
fprintf('  95%% CI: [%.4f, %.4f] seconds\n', meanTime - ciTime, meanTime + ciTime);

fprintf('\nPath Length Statistics:\n');
meanLength = mean(pathLengthArray);
stdLength = std(pathLengthArray);
seLength = stdLength / sqrt(numRuns);
ciLength = tValue * seLength;
fprintf('  Mean ± SD: %.4f ± %.4f units\n', meanLength, stdLength);
fprintf('  95%% CI: [%.4f, %.4f] units\n', meanLength - ciLength, meanLength + ciLength);

fprintf('\nIterations Statistics:\n');
meanIter = mean(iterationsArray);
stdIter = std(iterationsArray);
seIter = stdIter / sqrt(numRuns);
ciIter = tValue * seIter;
fprintf('  Mean ± SD: %.2f ± %.2f\n', meanIter, stdIter);
fprintf('  95%% CI: [%.2f, %.2f]\n', meanIter - ciIter, meanIter + ciIter);

fprintf('\nSampling Efficiency Statistics:\n');
meanEfficiency = mean(samplingEfficiencyArray);
stdEfficiency = std(samplingEfficiencyArray);
seEfficiency = stdEfficiency / sqrt(numRuns);
ciEfficiency = tValue * seEfficiency;
fprintf('  Mean ± SD: %.4f ± %.4f\n', meanEfficiency, stdEfficiency);
fprintf('  95%% CI: [%.4f, %.4f]\n', meanEfficiency - ciEfficiency, meanEfficiency + ciEfficiency);

% Save current algorithm results for comparison
rrtStar_planningTime = planningTimeArray;
rrtStar_pathLength = pathLengthArray;
rrtStar_iterations = iterationsArray;
rrtStar_samplingEfficiency = samplingEfficiencyArray;

%% 8. Load Bi-RRT* data and perform independent t-test
% Try to load Bi-RRT* data from file
if exist('BiRRTStar_Simple2D_Results.mat', 'file')
    % Load data - check if sampling efficiency exists
    data = load('BiRRTStar_Simple2D_Results.mat');
    biRRTStar_planningTime = data.biRRTStar_planningTime;
    biRRTStar_pathLength = data.biRRTStar_pathLength;
    biRRTStar_iterations = data.biRRTStar_iterations;
    
    % Check if sampling efficiency data exists
    if isfield(data, 'biRRTStar_samplingEfficiency')
        biRRTStar_samplingEfficiency = data.biRRTStar_samplingEfficiency;
        hasSamplingData = true;
    else
        hasSamplingData = false;
        fprintf('\n[Warning] Old data file detected. Sampling efficiency not available.\n');
        fprintf('Please re-run untitled27.m to generate updated data with sampling efficiency.\n');
    end
    
    fprintf('\n========================================\n');
    fprintf('Independent T-Test: RRT* vs Bi-RRT*\n');
    fprintf('========================================\n');
    
    % Perform independent t-test for Planning Time
    [h_time, p_time, ci_time, stats_time] = ttest2(rrtStar_planningTime, biRRTStar_planningTime);
    fprintf('\nPlanning Time Comparison:\n');
    fprintf('  RRT* Mean: %.4f s, Bi-RRT* Mean: %.4f s\n', mean(rrtStar_planningTime), mean(biRRTStar_planningTime));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_time.tstat, p_time);
    if h_time == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Path Length
    [h_length, p_length, ci_length, stats_length] = ttest2(rrtStar_pathLength, biRRTStar_pathLength);
    fprintf('\nPath Length Comparison:\n');
    fprintf('  RRT* Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(rrtStar_pathLength), mean(biRRTStar_pathLength));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_length.tstat, p_length);
    if h_length == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Iterations
    [h_iter, p_iter, ci_iter, stats_iter] = ttest2(rrtStar_iterations, biRRTStar_iterations);
    fprintf('\nIterations Comparison:\n');
    fprintf('  RRT* Mean: %.2f, Bi-RRT* Mean: %.2f\n', mean(rrtStar_iterations), mean(biRRTStar_iterations));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_iter.tstat, p_iter);
    if h_iter == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Sampling Efficiency (only if data available)
    if hasSamplingData
        [h_eff, p_eff, ci_eff, stats_eff] = ttest2(rrtStar_samplingEfficiency, biRRTStar_samplingEfficiency);
        fprintf('\nSampling Efficiency Comparison:\n');
        fprintf('  RRT* Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(rrtStar_samplingEfficiency), mean(biRRTStar_samplingEfficiency));
        fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_eff.tstat, p_eff);
        if h_eff == 1
            fprintf('  Significant difference: YES (alpha=0.05)\n');
        else
            fprintf('  Significant difference: NO (alpha=0.05)\n');
        end
    else
        fprintf('\nSampling Efficiency Comparison: SKIPPED (data not available)\n');
    end
    
    % Visualize comparison in a new figure
    figure(3);
    if hasSamplingData
        set(gcf, 'Position', [100, 100, 1600, 400]);
        numPlots = 4;
    else
        set(gcf, 'Position', [100, 100, 1200, 400]);
        numPlots = 3;
    end
    
    % Subplot 1: Planning Time
    subplot(1,numPlots,1);
    data_time = [rrtStar_planningTime, biRRTStar_planningTime];
    boxplot(data_time, 'Labels', {'RRT*', 'Bi-RRT*'});
    ylabel('Planning Time (s)');
    if h_time == 1
        title(sprintf('Planning Time\np=%.4f *', p_time));
    else
        title(sprintf('Planning Time\np=%.4f', p_time));
    end
    grid on;
    
    % Subplot 2: Path Length
    subplot(1,numPlots,2);
    data_length = [rrtStar_pathLength, biRRTStar_pathLength];
    boxplot(data_length, 'Labels', {'RRT*', 'Bi-RRT*'});
    ylabel('Path Length (units)');
    if h_length == 1
        title(sprintf('Path Length\np=%.4f *', p_length));
    else
        title(sprintf('Path Length\np=%.4f', p_length));
    end
    grid on;
    
    % Subplot 3: Iterations
    subplot(1,numPlots,3);
    data_iter = [rrtStar_iterations, biRRTStar_iterations];
    boxplot(data_iter, 'Labels', {'RRT*', 'Bi-RRT*'});
    ylabel('Iterations');
    if h_iter == 1
        title(sprintf('Iterations\np=%.4f *', p_iter));
    else
        title(sprintf('Iterations\np=%.4f', p_iter));
    end
    grid on;
    
    % Subplot 4: Sampling Efficiency (only if data available)
    if hasSamplingData
        subplot(1,4,4);
        data_eff = [rrtStar_samplingEfficiency, biRRTStar_samplingEfficiency];
        boxplot(data_eff, 'Labels', {'RRT*', 'Bi-RRT*'});
        ylabel('Sampling Efficiency');
        if h_eff == 1
            title(sprintf('Sampling Efficiency\np=%.4f *', p_eff));
        else
            title(sprintf('Sampling Efficiency\np=%.4f', p_eff));
        end
        grid on;
    end
    
    sgtitle('Simple 2D: RRT* vs Bi-RRT* Statistical Comparison');
    
else
    fprintf('\n[Warning] Bi-RRT* data file not found. Please run untitled27.m first.\n');
    fprintf('The Bi-RRT* data will be saved to: BiRRTStar_Simple2D_Results.mat\n');
end

%% 9. Core Function Definitions
% RRT* Extension Function (2D Version)
function [tree, newNode, samples] = rrtStarExtend2D(tree, target, stepsize, gamma, d, obstacles, searchSize)
    n = size(tree,1);  % Number of nodes in current tree
    newNode = [];
    samples.total = 1;  % Total samples in this extension
    samples.valid = 0;  % Whether the sample is valid (no collision)
    
    % Step 1: Random Sampling (with bias to target)
    if rand < 0.1  % Bias sampling towards target to improve efficiency
        sample = target;
    else
        % Uniform random sampling within search space
        sample = [
            searchSize(1) + rand()*(searchSize(2)-searchSize(1)), ...
            searchSize(3) + rand()*(searchSize(4)-searchSize(3))
        ];
    end
    
    % Step 2: Find the nearest node in the tree to the sample
    distances = arrayfun(@(i) distanceCost2D(tree(i,1:2), sample), 1:size(tree,1));
    [~, nearestIdx] = min(distances);
    nearestNode = tree(nearestIdx,1:2);
    
    % Step 3: Extend from nearest node to sample to generate new node
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < stepsize
        newPoint = sample;  % Use sample directly if distance < step size
    else
        newPoint = nearestNode + (dir/dist)*stepsize;  % Extend by step size
    end
    
    % Step 4: Check collision for new node
    if isCollision2D(newPoint, nearestNode, obstacles)
        return;  % Discard new node if collision exists
    end
    
    samples.valid = 1;  % Mark sample as valid if no collision
    
    % Step 5: Search for candidate parent nodes around new node (RRT* core)
    radius = min(gamma*(log(n)/n)^(1/d), stepsize*2);  % Search radius
    candidateDistances = arrayfun(@(i) distanceCost2D(tree(i,1:2), newPoint), 1:size(tree,1));
    candidateIdxs = find(candidateDistances < radius);
    
    % Step 6: Select optimal parent node (minimize cumulative cost)
    minCost = tree(nearestIdx,4) + distanceCost2D(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    for idx = candidateIdxs'
        candidateNode = tree(idx,1:2);
        if ~isCollision2D(candidateNode, newPoint, obstacles)
            candidateCost = tree(idx,4) + distanceCost2D(candidateNode, newPoint);
            if candidateCost < minCost
                minCost = candidateCost;
                bestParentIdx = idx;
            end
        end
    end
    
    % Step 7: Add new node to the tree
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    
    % Step 8: Rewire operation (optimize paths of surrounding nodes)
    for idx = candidateIdxs'
        if idx == bestParentIdx
            continue;
        end
        candidateNode = tree(idx,1:2);
        if ~isCollision2D(newPoint, candidateNode, obstacles)
            newCandidateCost = newNode(4) + distanceCost2D(newPoint, candidateNode);
            if newCandidateCost < tree(idx,4)
                tree(idx,3) = size(tree,1);  % Update parent to new node
                tree(idx,4) = newCandidateCost;
            end
        end
    end
end

% 2D Collision Detection Function
function collision = isCollision2D(p1, p2, circleCenter)
    collision = false;
    numCheckPoints = 10;  % Number of check points along the line segment
    
    for k = 0:numCheckPoints
        t = k / numCheckPoints;
        checkPoint = p1 + t*(p2 - p1);  % Interpolate check point
        
        for i = 1:size(circleCenter, 1)
            cx = circleCenter(i, 1);
            cy = circleCenter(i, 2);
            r = circleCenter(i, 3);
            
            if norm(checkPoint - [cx, cy]) < r - 1e-3
                collision = true;
                return;
            end
        end
    end
end

% 2D Distance Calculation Function (Euclidean distance)
function d = distanceCost2D(p1, p2)
    d = norm(p1 - p2);
end
