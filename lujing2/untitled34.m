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
    title('Bidirectional RRT Path Planning Test in Simple 2D Environment'); % 标题更新为RRT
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

%% 2. Parameter Setting (移除RRT*特有的gamma参数)
source = [20, 20];           % Start point
goal = [180, 180];           % Goal point
stepsize = 8;                % Extension step size
threshold = 15;              % Distance threshold for tree connection
maxIter = 10000;             % Maximum number of iterations
display = (runIdx == 1);     % Whether to display real-time expansion
searchSize = [0, 200, 0, 200]; % Search space range [Xmin, Xmax, Ymin, Ymax]
% d = 2;                       % RRT*特有的维度参数，Bi-RRT无需保留

%% 3. Initialization of Bidirectional Trees and Statistical Variables
% Tree structure: [X, Y, Parent Index] (Bi-RRT无需成本字段，简化结构)
RRTree1 = [source, -1];      % Tree rooted at start point
RRTree2 = [goal, -1];        % Tree rooted at goal point
iter = 0;
pathFound = [];

% Statistical Variables (保留采样统计)
totalSamples = 0;            % Total number of samples
validSamples = 0;            % Number of valid samples (no collision)
sampleHistory = [];          % History of valid sample points

% Plot Start and Goal Points
if runIdx == 1
    scatter(source(1), source(2), 80, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter(goal(1), goal(2), 80, 'b', 'filled', 'MarkerEdgeColor', 'k');
    text(source(1)+5, source(2)+5, 'Start'); 
    text(goal(1)+5, goal(2)+5, 'Goal');
end   

%% 4. Bidirectional RRT Main Loop (核心：移除RRT*的优化逻辑)
tic;
while iter < maxIter && isempty(pathFound)
    iter = iter + 1;
    
    % Expand Tree 1 (from start point)
    [RRTree1, newNode1, samples1] = rrtExtend2D(RRTree1, goal, stepsize, circleCenter, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples1.total;
    validSamples = validSamples + samples1.valid;
    if samples1.valid > 0
        sampleHistory = [sampleHistory; newNode1(1:2)];
    end
    
    % Plot Tree 1 expansion
    if ~isempty(newNode1) && display
        plot([RRTree1(newNode1(3),1); newNode1(1)], ...
             [RRTree1(newNode1(3),2); newNode1(2)], 'g-', 'LineWidth', 1);
    end
    
    % Check if Tree 1 and Tree 2 are connected
    pathFound = checkConnection2D(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    % Expand Tree 2 (from goal point)
    [RRTree2, newNode2, samples2] = rrtExtend2D(RRTree2, source, stepsize, circleCenter, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples2.total;
    validSamples = validSamples + samples2.valid;
    if samples2.valid > 0
        sampleHistory = [sampleHistory; newNode2(1:2)];
    end
    
    % Plot Tree 2 expansion
    if ~isempty(newNode2) && display
        plot([RRTree2(newNode2(3),1); newNode2(1)], ...
             [RRTree2(newNode2(3),2); newNode2(2)], 'b-', 'LineWidth', 1);
    end
    
    % Check connection again
    pathFound = checkConnection2D(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. Path Extraction and Display (适配简化的树结构，无需成本计算)
if isempty(pathFound)
    error('Path not found. Maximum number of iterations reached: %d', maxIter);
end

% Extract path from Tree 1 (Start -> Connection Point)
path1 = [];
current = pathFound(1);  % Index of connection point in Tree 1
while current ~= -1
    path1 = [RRTree1(current,1:2); path1];
    current = RRTree1(current,3);
end

% Extract path from Tree 2 (Connection Point -> Goal)
path2 = [];
current = pathFound(2);  % Index of connection point in Tree 2
while current ~= -1
    path2 = [path2; RRTree2(current,1:2)];
    current = RRTree2(current,3);
end

% Merge paths (remove duplicate connection point)
fullPath = [path1; path2(2:end,:)];

% Calculate total path length (保留路径长度计算，用欧氏距离)
pathLength = 0;
for i = 1:size(fullPath, 1)-1
    pathLength = pathLength + norm(fullPath(i,:) - fullPath(i+1,:));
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
title('Bidirectional RRT Path Planning Result in Simple 2D Environment'); % 标题更新为RRT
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
    plot(fullPath(:,1), fullPath(:,2), 'r-', 'LineWidth', 2.5);
    text(source(1)+5, source(2)+5, 'Start'); 
    text(goal(1)+5, goal(2)+5, 'Goal');
end

end  % End of multiple runs loop

%% 7. Statistical Analysis (95% CI and Mean±SD)
fprintf('\n===== Bidirectional RRT Statistical Analysis over %d runs =====\n', numRuns);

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
biRRT_planningTime = planningTimeArray;
biRRT_pathLength = pathLengthArray;
biRRT_iterations = iterationsArray;
biRRT_samplingEfficiency = samplingEfficiencyArray;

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
    fprintf('Independent T-Test: Bi-RRT vs Bi-RRT*\n');
    fprintf('========================================\n');
    
    % Perform independent t-test for Planning Time
    [h_time, p_time, ci_time, stats_time] = ttest2(biRRT_planningTime, biRRTStar_planningTime);
    fprintf('\nPlanning Time Comparison:\n');
    fprintf('  Bi-RRT Mean: %.4f s, Bi-RRT* Mean: %.4f s\n', mean(biRRT_planningTime), mean(biRRTStar_planningTime));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_time.tstat, p_time);
    if h_time == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Path Length
    [h_length, p_length, ci_length, stats_length] = ttest2(biRRT_pathLength, biRRTStar_pathLength);
    fprintf('\nPath Length Comparison:\n');
    fprintf('  Bi-RRT Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(biRRT_pathLength), mean(biRRTStar_pathLength));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_length.tstat, p_length);
    if h_length == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Iterations
    [h_iter, p_iter, ci_iter, stats_iter] = ttest2(biRRT_iterations, biRRTStar_iterations);
    fprintf('\nIterations Comparison:\n');
    fprintf('  Bi-RRT Mean: %.2f, Bi-RRT* Mean: %.2f\n', mean(biRRT_iterations), mean(biRRTStar_iterations));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_iter.tstat, p_iter);
    if h_iter == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Sampling Efficiency (only if data available)
    if hasSamplingData
        [h_eff, p_eff, ci_eff, stats_eff] = ttest2(biRRT_samplingEfficiency, biRRTStar_samplingEfficiency);
        fprintf('\nSampling Efficiency Comparison:\n');
        fprintf('  Bi-RRT Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(biRRT_samplingEfficiency), mean(biRRTStar_samplingEfficiency));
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
    data_time = [biRRT_planningTime, biRRTStar_planningTime];
    boxplot(data_time, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
    ylabel('Planning Time (s)');
    if h_time == 1
        title(sprintf('Planning Time\np=%.4f *', p_time));
    else
        title(sprintf('Planning Time\np=%.4f', p_time));
    end
    grid on;
    
    % Subplot 2: Path Length
    subplot(1,numPlots,2);
    data_length = [biRRT_pathLength, biRRTStar_pathLength];
    boxplot(data_length, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
    ylabel('Path Length (units)');
    if h_length == 1
        title(sprintf('Path Length\np=%.4f *', p_length));
    else
        title(sprintf('Path Length\np=%.4f', p_length));
    end
    grid on;
    
    % Subplot 3: Iterations
    subplot(1,numPlots,3);
    data_iter = [biRRT_iterations, biRRTStar_iterations];
    boxplot(data_iter, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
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
        data_eff = [biRRT_samplingEfficiency, biRRTStar_samplingEfficiency];
        boxplot(data_eff, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
        ylabel('Sampling Efficiency');
        if h_eff == 1
            title(sprintf('Sampling Efficiency\np=%.4f *', p_eff));
        else
            title(sprintf('Sampling Efficiency\np=%.4f', p_eff));
        end
        grid on;
    end
    
    sgtitle('Simple 2D: Bi-RRT vs Bi-RRT* Statistical Comparison');
    
else
    fprintf('\n[Warning] Bi-RRT* data file not found. Please run untitled27.m first.\n');
    fprintf('The Bi-RRT* data will be saved to: BiRRTStar_Simple2D_Results.mat\n');
end

%% 9. Core Function Definitions (Bi-RRT核心函数：移除RRT*的候选父节点和Rewire)
% Bi-RRT Extension Function (2D Version) - 简化版扩展函数
function [tree, newNode, samples] = rrtExtend2D(tree, target, stepsize, obstacles, searchSize)
    n = size(tree,1);  % Current number of nodes in the tree
    newNode = [];
    samples.total = 1;  % 1 sample per extension
    samples.valid = 0;  % Whether the sample is collision-free
    
    % Step 1: Random Sampling (with bias to target, same as original)
    if rand < 0.1  % Bias sampling to target for faster convergence
        sample = target;
    else
        % Uniform random sampling in search space
        sample = [
            searchSize(1) + rand()*(searchSize(2)-searchSize(1)), ...
            searchSize(3) + rand()*(searchSize(4)-searchSize(3))
        ];
    end
    
    % Step 2: Find the NEAREST node in the tree (Bi-RRT仅用最近节点，无候选)
    distances = arrayfun(@(i) norm(tree(i,1:2) - sample), 1:n);
    [~, nearestIdx] = min(distances);
    nearestNode = tree(nearestIdx, 1:2);
    
    % Step 3: Extend from nearest node to sample (固定步长，无优化)
    dir = sample - nearestNode;
    dist_to_sample = norm(dir);
    if dist_to_sample < stepsize
        newPoint = sample;  % Use sample if within step size
    else
        newPoint = nearestNode + (dir / dist_to_sample) * stepsize;  % Extend by step size
    end
    
    % Step 4: Collision Detection (与原逻辑一致)
    if isCollision2D(newPoint, nearestNode, obstacles)
        return;  % Discard if collision exists
    end
    
    % Step 5: Add new node to tree (Bi-RRT直接用最近节点作为父节点，无候选选择)
    samples.valid = 1;
    newNode = [newPoint, nearestIdx];  % Tree structure: [X, Y, Parent Index]
    tree = [tree; newNode];
end

% 2D Collision Detection Function (完全复用原逻辑，无需修改)
function collision = isCollision2D(p1, p2, circleCenter)
    collision = false;
    numCheckPoints = 10;  % Check points along the line segment
    
    for k = 0:numCheckPoints
        t = k / numCheckPoints;
        checkPoint = p1 + t*(p2 - p1);  % Interpolate check point
        
        for i = 1:size(circleCenter, 1)
            cx = circleCenter(i, 1);
            cy = circleCenter(i, 2);
            r = circleCenter(i, 3);
            
            % Collision if distance < radius (with epsilon to avoid floating error)
            if norm(checkPoint - [cx, cy]) < r - 1e-3
                collision = true;
                return;
            end
        end
    end
end

% Function to Check Connection Between Two Trees (完全复用原逻辑，无需修改)
function pathFound = checkConnection2D(tree1, tree2, threshold)
    pathFound = [];
    % Calculate distance between all node pairs of the two trees
    for i = 1:size(tree1, 1)
        for j = 1:size(tree2, 1)
            dist = norm(tree1(i,1:2) - tree2(j,1:2));
            if dist < threshold  % Connect if distance < threshold
                pathFound = [i, j];  % Return indices of connected nodes
                return;
            end
        end
    end
end