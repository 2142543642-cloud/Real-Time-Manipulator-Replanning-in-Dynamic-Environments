clc; clear; close all; warning off;

%% 1. Obstacle Definition and Visualization
sphereCenters = [100, 100, 100; 50, 50, 50; 100, 40, 60; 150, 100, 100; 60, 130, 50];  % Sphere centers
sphereRadii = [50; 20; 20; 15; 15];  % Sphere radii
cylinderCenters = [10, 100; 40, 40];  % Cylinder centers (x, y)
cylinderRadii = [10; 20];  % Cylinder radii
cylinderHeights = [200; 150];  % Cylinder heights

% Plot obstacles
figure(1);
[x, y, z] = sphere;
for i = 1:size(sphereCenters, 1)
    h = mesh(sphereRadii(i)*x + sphereCenters(i, 1), sphereRadii(i)*y + sphereCenters(i, 2), sphereRadii(i)*z + sphereCenters(i, 3));
    set(h, 'FaceAlpha', 0.3);
    hold on; axis equal;
end
for i = 1:size(cylinderCenters, 1)
    [x_cyl, y_cyl, z_cyl] = cylinder(cylinderRadii(i));
    h = mesh(x_cyl + cylinderCenters(i, 1), y_cyl + cylinderCenters(i, 2), z_cyl*cylinderHeights(i));
    set(h, 'FaceAlpha', 0.3);
    hold on;
end

%% 2. Parameter Settings
startPoint = [10, 10, 10];  % Start point
goalPoint = [150, 150, 150];  % Goal point
stepSize = 10;  % Extension step size
connectionThreshold = 10;  % Tree connection threshold
maxIterations = 20000;  % Maximum number of iterations
realTimeDisplay = false;  % Real-time display switch (关闭以加快运行)
searchSpace = [200, 200, 200];  % Search space dimensions
gamma = 1.5;  % RRT* search radius coefficient
dimension = 3;  % Spatial dimension
numRuns = 30;  % 运行次数用于统计分析

%% 2.5 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
prunedPathLengths = zeros(numRuns, 1);
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % Initialize Bidirectional Trees and Sampling Statistics
    % Tree structure: [x, y, z, parent index, cumulative cost]
    RRTree1 = [startPoint, -1, 0];  % Tree from start point
    RRTree2 = [goalPoint, -1, 0];  % Tree from goal point
    iteration = 0;
    pathFound = [];

    % Sampling statistics (for recording only, no display)
    totalSamples = 0;       
    validSamples = 0;       
    sampleHistory = [];     

    % Plot start and goal points (no text labels) - 仅第一次运行
    if runIdx == 1
        scatter3(startPoint(1), startPoint(2), startPoint(3), 60, "filled", "g", "MarkerEdgeColor", "k");
        scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 60, "filled", "b", "MarkerEdgeColor", "k");
        hold on;
    end

%% 4. Bidirectional RRT* Main Loop
tic;
while iteration < maxIterations && isempty(pathFound)
    iteration = iteration + 1;
    
    % Extend first tree (from start point)
    [RRTree1, newNode1, samples1] = rrtStarExtend(RRTree1, RRTree2, goalPoint, stepSize, ...
        gamma, dimension, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace);
    
    % Update sampling statistics (record only)
    totalSamples = totalSamples + samples1.total;
    validSamples = validSamples + samples1.valid;
    if samples1.total > 0
        sampleHistory = [sampleHistory; samples1.point];
    end
    
    % Visualize Tree 1 extension (no text)
    if ~isempty(newNode1) && realTimeDisplay
        plot3([RRTree1(newNode1(4), 1); newNode1(1)], ...
              [RRTree1(newNode1(4), 2); newNode1(2)], ...
              [RRTree1(newNode1(4), 3); newNode1(3)], 'b-', 'LineWidth', 1);
    end
    
    % Check connection
    pathFound = checkConnection(RRTree1, RRTree2, connectionThreshold);
    if ~isempty(pathFound)
        break;
    end
    
    % Extend second tree (from goal point)
    [RRTree2, newNode2, samples2] = rrtStarExtend(RRTree2, RRTree1, startPoint, stepSize, ...
        gamma, dimension, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace);
    
    % Update sampling statistics (record only)
    totalSamples = totalSamples + samples2.total;
    validSamples = validSamples + samples2.valid;
    if samples2.total > 0
        sampleHistory = [sampleHistory; samples2.point];
    end
    
    % Visualize Tree 2 extension (no text)
    if ~isempty(newNode2) && realTimeDisplay
        plot3([RRTree2(newNode2(4), 1); newNode2(1)], ...
              [RRTree2(newNode2(4), 2); newNode2(2)], ...
              [RRTree2(newNode2(4), 3); newNode2(3)], 'r-', 'LineWidth', 1);
    end
    
    % Check connection
    pathFound = checkConnection(RRTree1, RRTree2, connectionThreshold);
    if ~isempty(pathFound)
        break;
    end
    
    if realTimeDisplay, pause(0.01); end
end
planningTime = toc;

%% 5. Path Extraction and Optimization (Greedy Pruning Only)
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        prunedPathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % Extract raw path
    path1 = [];
    current = pathFound(1);  % Meeting node in Tree 1
    while current ~= -1
        path1 = [RRTree1(current, 1:3); path1];
        current = RRTree1(current, 4);
    end

    path2 = [];
    current = pathFound(2);  % Meeting node in Tree 2
    while current ~= -1
        path2 = [path2; RRTree2(current, 1:3)];
        current = RRTree2(current, 4);
    end
    rawPath = [path1; path2(2:end, :)];  % Merge paths (remove duplicate)

    % Prune path with greedy algorithm
    prunedPath = greedyPathPrune(rawPath, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights);
    
    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    prunedPathLengths(runIdx) = calculatePathLength(prunedPath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalPrunedPath = prunedPath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 (RRT* + 贪心剪裁) ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validPrunedPathLengths = prunedPathLengths(~isnan(prunedPathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值和标准差
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanPrunedPathLength = mean(validPrunedPathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdPrunedPathLength = std(validPrunedPathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间
alpha_level = 0.05;
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validPrunedPathLengths);
n4 = length(validSamplingEfficiency);

ci95_planningTime = tinv(1-alpha_level/2, max(n1-1,1)) * stdPlanningTime / sqrt(n1);
ci95_pathLength = tinv(1-alpha_level/2, max(n2-1,1)) * stdPathLength / sqrt(n2);
ci95_prunedPathLength = tinv(1-alpha_level/2, max(n3-1,1)) * stdPrunedPathLength / sqrt(n3);
ci95_samplingEfficiency = tinv(1-alpha_level/2, max(n4-1,1)) * stdSamplingEfficiency / sqrt(n4);

% 打印结果
fprintf('成功运行次数: %d/%d\n', n1, numRuns);
fprintf('\n规划时间 (秒):\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanPlanningTime, ci95_planningTime, ...
    meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime);

fprintf('\n原始路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanPathLength, ci95_pathLength, ...
    meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength);

fprintf('\n剪裁路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanPrunedPathLength, ci95_prunedPathLength, ...
    meanPrunedPathLength - ci95_prunedPathLength, meanPrunedPathLength + ci95_prunedPathLength);

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用（RRT*系列对比）
validClippedPathLengths = validPrunedPathLengths;  % 重命名以统一接口
save('results_rrtstar_greedy.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validClippedPathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他RRT*方法对比
fprintf('\n========== 显著性检验 (RRT*系列) ==========\n');
fprintf('本方法：贪心剪裁\n\n');

% 检查其他方法的数据
file_noopt = exist('results_rrtstar_noopt.mat', 'file');
file_spline = exist('results_rrtstar_spline.mat', 'file');
file_fusion = exist('results_rrtstar_fusion.mat', 'file');

if file_noopt || file_spline || file_fusion
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (贪心):     均值=%.2f\n', meanPrunedPathLength);
    
    if file_noopt
        data_noopt = load('results_rrtstar_noopt.mat');
        [~, p_noopt] = ttest(validPrunedPathLengths, data_noopt.validPathLengths);
        delta = mean(validPrunedPathLengths) - mean(data_noopt.validPathLengths);
        pct = -delta / mean(data_noopt.validPathLengths) * 100;
        fprintf('  vs 无优化:       均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_noopt.validPathLengths), delta, pct, p_noopt, getSignificanceLabel(p_noopt));
    end
    
    if file_spline
        data_spline = load('results_rrtstar_spline.mat');
        [~, p_spline] = ttest(validPrunedPathLengths, data_spline.validSplinePathLengths);
        delta = mean(validPrunedPathLengths) - mean(data_spline.validSplinePathLengths);
        pct = delta / mean(validPrunedPathLengths) * 100;
        fprintf('  vs 样条平滑:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_spline.validSplinePathLengths), delta, pct, p_spline, getSignificanceLabel(p_spline));
    end
    
    if file_fusion
        data_fusion = load('results_rrtstar_fusion.mat');
        [~, p_fusion] = ttest(validPrunedPathLengths, data_fusion.validSplinePathLengths);
        delta = mean(validPrunedPathLengths) - mean(data_fusion.validSplinePathLengths);
        pct = delta / mean(validPrunedPathLengths) * 100;
        fprintf('  vs 贪心+样条:    均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_fusion.validSplinePathLengths), delta, pct, p_fusion, getSignificanceLabel(p_fusion));
    end
    
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3 n4;

%% 6. Final Visualization (Title Text Only)
figure(2);
% Redraw obstacles
[x, y, z] = sphere;
for i = 1:size(sphereCenters, 1)
    h = mesh(sphereRadii(i)*x + sphereCenters(i, 1), sphereRadii(i)*y + sphereCenters(i, 2), sphereRadii(i)*z + sphereCenters(i, 3));
    set(h, 'FaceAlpha', 0.3);
    hold on; axis equal;
end
for i = 1:size(cylinderCenters, 1)
    [x_cyl, y_cyl, z_cyl] = cylinder(cylinderRadii(i));
    h = mesh(x_cyl + cylinderCenters(i, 1), y_cyl + cylinderCenters(i, 2), z_cyl*cylinderHeights(i));
    set(h, 'FaceAlpha', 0.3);
    hold on;
end

% Plot core elements (no text labels)
scatter3(finalSampleHistory(:, 1), finalSampleHistory(:, 2), finalSampleHistory(:, 3), 5, 'y.', 'filled');
scatter3(startPoint(1), startPoint(2), startPoint(3), 60, "filled", "g", "MarkerEdgeColor", "k");
scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 60, "filled", "b", "MarkerEdgeColor", "k");
plot3(finalRawPath(:, 1), finalRawPath(:, 2), finalRawPath(:, 3), 'k--', 'LineWidth', 1.5);  % Raw path
plot3(finalPrunedPath(:, 1), finalPrunedPath(:, 2), finalPrunedPath(:, 3), 'r-', 'LineWidth', 2);  % Pruned path

% Keep only title
title('Bidirectional RRT* Path Optimization Result (Greedy Pruning Only)');
axis tight;
box on;

%% 7. 统计数据可视化
figure(3);
set(gcf, 'Position', [100, 100, 1200, 800]);

subplot(2, 2, 1);
histogram(validPlanningTimes, 15, 'FaceColor', [0.2, 0.6, 0.8]);
hold on;
xline(meanPlanningTime, 'r-', 'LineWidth', 2);
xline(meanPlanningTime - ci95_planningTime, 'r--', 'LineWidth', 1.5);
xline(meanPlanningTime + ci95_planningTime, 'r--', 'LineWidth', 1.5);
xlabel('规划时间 (秒)'); ylabel('频次');
title(sprintf('规划时间分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPlanningTime, meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime));
grid on;

subplot(2, 2, 2);
histogram(validPathLengths, 15, 'FaceColor', [0.8, 0.4, 0.2]);
hold on;
xline(meanPathLength, 'r-', 'LineWidth', 2);
xline(meanPathLength - ci95_pathLength, 'r--', 'LineWidth', 1.5);
xline(meanPathLength + ci95_pathLength, 'r--', 'LineWidth', 1.5);
xlabel('路径长度'); ylabel('频次');
title(sprintf('原始路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPathLength, meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength));
grid on;

subplot(2, 2, 3);
histogram(validPrunedPathLengths, 15, 'FaceColor', [0.4, 0.8, 0.4]);
hold on;
xline(meanPrunedPathLength, 'r-', 'LineWidth', 2);
xline(meanPrunedPathLength - ci95_prunedPathLength, 'r--', 'LineWidth', 1.5);
xline(meanPrunedPathLength + ci95_prunedPathLength, 'r--', 'LineWidth', 1.5);
xlabel('剪裁路径长度'); ylabel('频次');
title(sprintf('剪裁路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPrunedPathLength, meanPrunedPathLength - ci95_prunedPathLength, meanPrunedPathLength + ci95_prunedPathLength));
grid on;

subplot(2, 2, 4);
histogram(validSamplingEfficiency, 15, 'FaceColor', [0.8, 0.6, 0.8]);
hold on;
xline(meanSamplingEfficiency, 'r-', 'LineWidth', 2);
xline(meanSamplingEfficiency - ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xline(meanSamplingEfficiency + ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xlabel('采样效率 (%)'); ylabel('频次');
title(sprintf('采样效率分布\n均值=%.2f%%, 95%%CI=[%.2f%%, %.2f%%]', ...
    meanSamplingEfficiency, meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency));
grid on;

sgtitle(sprintf('RRT* + 贪心剪裁算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');
% RRT* extension function with sampling statistics
function [tree, newNode, samples] = rrtStarExtend(tree, otherTree, target, stepSize, gamma, dimension, ...
    sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace)
    n = size(tree, 1);
    newNode = [];
    samples = struct('total', 1, 'valid', 0, 'point', []);
    
    % Sampling strategy (10% target bias)
    if rand < 0.1
        sample = target;
    else
        sample = [rand*searchSpace(1), rand*searchSpace(2), rand*searchSpace(3)];
    end
    samples.point = sample;
    
    % Find nearest node
    [~, nearestIdx] = min(pdist2(tree(:, 1:3), sample));
    nearestNode = tree(nearestIdx, 1:3);
    
    % Generate new node
    direction = sample - nearestNode;
    distance = norm(direction);
    if distance < eps, return; end
    newPoint = nearestNode + (direction/distance)*min(stepSize, distance);
    
    % Collision detection
    if isCollision(newPoint, nearestNode, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
        return;
    end
    
    % Select optimal parent
    radius = min(gamma*(log(n)/n)^(1/dimension), stepSize*2);
    candidateIdxs = find(pdist2(tree(:, 1:3), newPoint) < radius);
    minCost = tree(nearestIdx, 5) + distanceCost3(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    
    for idx = candidateIdxs'
        candidateNode = tree(idx, 1:3);
        if ~isCollision(candidateNode, newPoint, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
            candidateCost = tree(idx, 5) + distanceCost3(candidateNode, newPoint);
            if candidateCost < minCost
                minCost = candidateCost;
                bestParentIdx = idx;
            end
        end
    end
    
    % Add new node
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    samples.valid = 1;
    
    % Rewire optimization
    for idx = candidateIdxs'
        if idx == bestParentIdx, continue; end
        candidateNode = tree(idx, 1:3);
        if ~isCollision(newPoint, candidateNode, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
            newCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCost < tree(idx, 5)
                tree(idx, 4) = size(tree, 1);
                tree(idx, 5) = newCost;
            end
        end
    end
end

% Greedy path pruning algorithm
function prunedPath = greedyPathPrune(rawPath, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
    prunedPath = rawPath(1, :);
    currentIdx = 1;
    n = size(rawPath, 1);
    
    while currentIdx < n
        % Attempt maximum jump
        for i = n:-1:currentIdx+1
            if ~isCollision(rawPath(currentIdx, :), rawPath(i, :), sphereCenters, sphereRadii, ...
                    cylinderCenters, cylinderRadii, cylinderHeights)
                prunedPath = [prunedPath; rawPath(i, :)];
                currentIdx = i;
                break;
            end
        end
        % Move sequentially if jump fails
        if currentIdx == size(prunedPath, 1)
            currentIdx = currentIdx + 1;
            if currentIdx <= n
                prunedPath = [prunedPath; rawPath(currentIdx, :)];
            else
                break;
            end
        end
    end
end

% Collision detection between two points
function collision = isCollision(p1, p2, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
    collision = false;
    numCheck = 15;
    for k = 0:numCheck
        checkPoint = p1 + k/numCheck*(p2 - p1);
        
        % Sphere collision check
        for i = 1:size(sphereCenters, 1)
            if norm(checkPoint - sphereCenters(i, :)) < sphereRadii(i) - 1e-3
                collision = true;
                return;
            end
        end
        
        % Cylinder collision check
        for i = 1:size(cylinderCenters, 1)
            cylCenterXY = cylinderCenters(i, :);
            cylRadius = cylinderRadii(i);
            cylHeight = cylinderHeights(i);
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight
                if norm(checkPoint(1:2) - cylCenterXY) < cylRadius - 1e-3
                    collision = true;
                    return;
                end
            end
        end
    end
end

% Full path collision check
function valid = checkFullPathCollision(path, sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
    valid = true;
    for i = 1:size(path, 1)-1
        if isCollision(path(i, :), path(i+1, :), sphereCenters, sphereRadii, cylinderCenters, cylinderRadii, cylinderHeights)
            valid = false;
            return;
        end
    end
end

% Euclidean distance calculation
function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);
end

% Tree connection check
function pathFound = checkConnection(tree1, tree2, threshold)
    pathFound = [];
    distMatrix = pdist2(tree1(:, 1:3), tree2(:, 1:3));
    [minDist, idx] = min(distMatrix(:));
    if minDist < threshold
        [i, j] = ind2sub(size(distMatrix), idx);
        pathFound = [i, j];
    end
end

% Calculate total path length
function length = calculatePathLength(path)
    length = 0;
    for i = 1:size(path, 1)-1
        length = length + norm(path(i+1, :) - path(i, :));
    end
end

% Get significance label for p-value
function label = getSignificanceLabel(p)
    if p < 0.001
        label = '***';
    elseif p < 0.01
        label = '**';
    elseif p < 0.05
        label = '*';
    else
        label = 'ns';
    end
end