clc; clear; close all; warning off;

%% 1. Obstacle Definition and Visualization
sphereCenters = [100, 100, 100; 50, 50, 50; 100, 40, 60; 150, 100, 100; 60, 130, 50];  % Sphere centers
radii = [50; 20; 20; 15; 15];  % Sphere radii
cylinderCenters = [10, 100; 40, 40];  % Cylinder centers (x,y)
cylinderRadii = [10; 20];  % Cylinder radii
cylinderHeights = [200; 150];  % Cylinder heights

% Plot obstacles
figure(1);
[x, y, z] = sphere;
for i = 1:size(sphereCenters, 1)
    h = mesh(radii(i)*x + sphereCenters(i, 1), radii(i)*y + sphereCenters(i, 2), radii(i)*z + sphereCenters(i, 3));
    set(h, 'FaceAlpha', 0.3);  % Transparent display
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
realTimeDisplay = false;  % Real-time display switch (关闭以加快多次运行)
searchSpace = [200, 200, 200];  % Search space dimensions
gamma = 1.5;  % RRT* search radius coefficient
dimension = 3;  % Spatial dimension
numRuns = 30;  % 运行次数用于统计分析

%% 2.5 统计数据存储
planningTimes = zeros(numRuns, 1);  % 规划时间
pathLengths = zeros(numRuns, 1);    % 路径长度
smoothPathLengths = zeros(numRuns, 1);  % 平滑后路径长度
samplingEfficiency = zeros(numRuns, 1);  % 采样效率

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % Initialize Bidirectional Trees and Sampling Statistics
    % Tree structure: [x, y, z, parent index, cumulative cost]
    RRTree1 = [startPoint, -1, 0];  % Tree from start
    RRTree2 = [goalPoint, -1, 0];   % Tree from goal
    iteration = 0;
    pathFound = [];

    % Sampling statistics variables
    totalSamples = 0;       
    validSamples = 0;       
    sampleHistory = [];     

    % Plot start and goal points (仅第一次运行时)
    if runIdx == 1
        scatter3(startPoint(1), startPoint(2), startPoint(3), 60, "filled", "g", "MarkerEdgeColor", "k");
        scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 60, "filled", "b", "MarkerEdgeColor", "k");
        hold on;
    end

%% 4. Bidirectional RRT* Main Loop
tic;
while iteration < maxIterations && isempty(pathFound)
    iteration = iteration + 1;
    
    % Extend first tree (from start)
    [RRTree1, newNode1, samples1] = rrtStarExtend(RRTree1, RRTree2, goalPoint, stepSize, ...
        gamma, dimension, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples1.total;
    validSamples = validSamples + samples1.valid;
    if samples1.total > 0
        sampleHistory = [sampleHistory; samples1.point];
    end
    
    % Visualize tree 1 extension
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
    
    % Extend second tree (from goal)
    [RRTree2, newNode2, samples2] = rrtStarExtend(RRTree2, RRTree1, startPoint, stepSize, ...
        gamma, dimension, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples2.total;
    validSamples = validSamples + samples2.valid;
    if samples2.total > 0
        sampleHistory = [sampleHistory; samples2.point];
    end
    
    % Visualize tree 2 extension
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

%% 5. Path Extraction and Smoothing
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        smoothPathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % Extract raw path
    path1 = [];
    current = pathFound(1);  % Meeting node in tree1
    while current ~= -1
        path1 = [RRTree1(current, 1:3); path1];
        current = RRTree1(current, 4);
    end

    path2 = [];
    current = pathFound(2);  % Meeting node in tree2
    while current ~= -1
        path2 = [path2; RRTree2(current, 1:3)];
        current = RRTree2(current, 4);
    end
    rawPath = [path1; path2(2:end, :)];  % Merge paths (remove duplicate)

    % Smooth path using cubic spline interpolation (reduced density to avoid path inflation)
    splinePath = cubicSplineInterpolation(rawPath, 5);  % 5 interpolation points per segment

    % Verify smoothed path for collisions (fall back to raw path if collision)
    if ~checkFullPathCollision(splinePath, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
        splinePath = rawPath;  % Revert to raw path if collision detected
    end
    
    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    smoothPathLengths(runIdx) = calculatePathLength(splinePath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalSplinePath = splinePath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validSmoothPathLengths = smoothPathLengths(~isnan(smoothPathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanSmoothPathLength = mean(validSmoothPathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

% 计算标准差
stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdSmoothPathLength = std(validSmoothPathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间 (使用t分布)
alpha_level = 0.05;  % 显著性水平
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validSmoothPathLengths);
n4 = length(validSamplingEfficiency);

if n1 > 1
    tValue1 = tinv(1-alpha_level/2, n1-1);
    ci95_planningTime = tValue1 * stdPlanningTime / sqrt(n1);
else
    ci95_planningTime = NaN;
end

if n2 > 1
    tValue2 = tinv(1-alpha_level/2, n2-1);
    ci95_pathLength = tValue2 * stdPathLength / sqrt(n2);
else
    ci95_pathLength = NaN;
end

if n3 > 1
    tValue3 = tinv(1-alpha_level/2, n3-1);
    ci95_smoothPathLength = tValue3 * stdSmoothPathLength / sqrt(n3);
else
    ci95_smoothPathLength = NaN;
end

if n4 > 1
    tValue4 = tinv(1-alpha_level/2, n4-1);
    ci95_samplingEfficiency = tValue4 * stdSamplingEfficiency / sqrt(n4);
else
    ci95_samplingEfficiency = NaN;
end

% 打印结果
fprintf('成功运行次数: %d/%d\n', length(validPlanningTimes), numRuns);
fprintf('\n规划时间 (秒):\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanPlanningTime, ci95_planningTime, ...
    meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime);

fprintf('\n原始路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanPathLength, ci95_pathLength, ...
    meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength);

fprintf('\n平滑路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanSmoothPathLength, ci95_smoothPathLength, ...
    meanSmoothPathLength - ci95_smoothPathLength, meanSmoothPathLength + ci95_smoothPathLength);

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用（RRT*系列对比）
validSplinePathLengths = validSmoothPathLengths;  % 重命名以统一接口
save('results_rrtstar_spline.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validSplinePathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他RRT*方法对比
fprintf('\n========== 显著性检验 (RRT*系列) ==========\n');
fprintf('本方法：样条平滑\n\n');

% 检查其他方法的数据
file_noopt = exist('results_rrtstar_noopt.mat', 'file');
file_greedy = exist('results_rrtstar_greedy.mat', 'file');
file_fusion = exist('results_rrtstar_fusion.mat', 'file');

if file_noopt || file_greedy || file_fusion
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (样条):     均值=%.2f\n', meanSmoothPathLength);
    
    if file_noopt
        data_noopt = load('results_rrtstar_noopt.mat');
        [~, p_noopt] = ttest(validSmoothPathLengths, data_noopt.validPathLengths);
        delta = mean(validSmoothPathLengths) - mean(data_noopt.validPathLengths);
        pct = delta / mean(data_noopt.validPathLengths) * 100;
        fprintf('  vs 无优化:       均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_noopt.validPathLengths), delta, pct, p_noopt, getSignificanceLabel(p_noopt));
    end
    
    if file_greedy
        data_greedy = load('results_rrtstar_greedy.mat');
        [~, p_greedy] = ttest(validSmoothPathLengths, data_greedy.validClippedPathLengths);
        delta = mean(validSmoothPathLengths) - mean(data_greedy.validClippedPathLengths);
        pct = delta / mean(validSmoothPathLengths) * 100;
        fprintf('  vs 贪心剪裁:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_greedy.validClippedPathLengths), delta, pct, p_greedy, getSignificanceLabel(p_greedy));
    end
    
    if file_fusion
        data_fusion = load('results_rrtstar_fusion.mat');
        [~, p_fusion] = ttest(validSmoothPathLengths, data_fusion.validSplinePathLengths);
        delta = mean(validSmoothPathLengths) - mean(data_fusion.validSplinePathLengths);
        pct = delta / mean(validSmoothPathLengths) * 100;
        fprintf('  vs 贪心+样条:    均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_fusion.validSplinePathLengths), delta, pct, p_fusion, getSignificanceLabel(p_fusion));
    end
    
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

% 清除临时统计变量，避免与图形函数冲突
clear alpha_level n1 n2 n3 n4 tValue1 tValue2 tValue3 tValue4;

%% 6. Final Visualization
figure(2);
% Redraw obstacles
[x, y, z] = sphere;
for i = 1:size(sphereCenters, 1)
    h = mesh(radii(i)*x + sphereCenters(i, 1), radii(i)*y + sphereCenters(i, 2), radii(i)*z + sphereCenters(i, 3));
    set(h, 'FaceAlpha', 0.3);
    hold on; axis equal;
end
for i = 1:size(cylinderCenters, 1)
    [x_cyl, y_cyl, z_cyl] = cylinder(cylinderRadii(i));
    h = mesh(x_cyl + cylinderCenters(i, 1), y_cyl + cylinderCenters(i, 2), z_cyl*cylinderHeights(i));
    set(h, 'FaceAlpha', 0.3);
    hold on;
end

% Plot core graphic elements
scatter3(finalSampleHistory(:, 1), finalSampleHistory(:, 2), finalSampleHistory(:, 3), 5, 'y.', 'filled');
scatter3(startPoint(1), startPoint(2), startPoint(3), 60, "filled", "g", "MarkerEdgeColor", "k");
scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 60, "filled", "b", "MarkerEdgeColor", "k");
plot3(finalRawPath(:, 1), finalRawPath(:, 2), finalRawPath(:, 3), 'k--', 'LineWidth', 1.5);  % Raw path
plot3(finalSplinePath(:, 1), finalSplinePath(:, 2), finalSplinePath(:, 3), 'r-', 'LineWidth', 2);  % Smoothed path

% Title
title('双向RRT*路径优化结果（三次样条插值）');

% Optimize plot display
axis tight;
box on;

%% 7. 统计数据可视化
figure(3);
set(gcf, 'Position', [100, 100, 1200, 800]);

% 子图1: 规划时间
subplot(2, 2, 1);
histogram(validPlanningTimes, 15, 'FaceColor', [0.2, 0.6, 0.8]);
hold on;
xline(meanPlanningTime, 'r-', 'LineWidth', 2, 'Label', '均值');
xline(meanPlanningTime - ci95_planningTime, 'r--', 'LineWidth', 1.5);
xline(meanPlanningTime + ci95_planningTime, 'r--', 'LineWidth', 1.5);
xlabel('规划时间 (秒)');
ylabel('频次');
title(sprintf('规划时间分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPlanningTime, meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime));
grid on;

% 子图2: 原始路径长度
subplot(2, 2, 2);
histogram(validPathLengths, 15, 'FaceColor', [0.8, 0.4, 0.2]);
hold on;
xline(meanPathLength, 'r-', 'LineWidth', 2, 'Label', '均值');
xline(meanPathLength - ci95_pathLength, 'r--', 'LineWidth', 1.5);
xline(meanPathLength + ci95_pathLength, 'r--', 'LineWidth', 1.5);
xlabel('路径长度');
ylabel('频次');
title(sprintf('原始路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPathLength, meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength));
grid on;

% 子图3: 平滑路径长度
subplot(2, 2, 3);
histogram(validSmoothPathLengths, 15, 'FaceColor', [0.4, 0.8, 0.4]);
hold on;
xline(meanSmoothPathLength, 'r-', 'LineWidth', 2, 'Label', '均值');
xline(meanSmoothPathLength - ci95_smoothPathLength, 'r--', 'LineWidth', 1.5);
xline(meanSmoothPathLength + ci95_smoothPathLength, 'r--', 'LineWidth', 1.5);
xlabel('平滑路径长度');
ylabel('频次');
title(sprintf('平滑路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanSmoothPathLength, meanSmoothPathLength - ci95_smoothPathLength, meanSmoothPathLength + ci95_smoothPathLength));
grid on;

% 子图4: 采样效率
subplot(2, 2, 4);
histogram(validSamplingEfficiency, 15, 'FaceColor', [0.8, 0.6, 0.8]);
hold on;
xline(meanSamplingEfficiency, 'r-', 'LineWidth', 2, 'Label', '均值');
xline(meanSamplingEfficiency - ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xline(meanSamplingEfficiency + ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xlabel('采样效率 (%)');
ylabel('频次');
title(sprintf('采样效率分布\n均值=%.2f%%, 95%%CI=[%.2f%%, %.2f%%]', ...
    meanSamplingEfficiency, meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency));
grid on;

sgtitle(sprintf('双向RRT*算法性能统计分析 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 8. Core Function Definitions

% RRT* extension function
function [tree, newNode, samples] = rrtStarExtend(tree, otherTree, target, stepSize, gamma, dimension, ...
    sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights, searchSpace)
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
    if distance < eps, return; end  % Invalid direction vector
    newPoint = nearestNode + (direction/distance)*min(stepSize, distance);  % Limit step size
    
    % Collision detection
    if isCollision(newPoint, nearestNode, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
        return;
    end
    
    % Optimal parent selection
    radius = min(gamma*(log(n)/n)^(1/dimension), stepSize*2);  % Adaptive search radius
    candidateIdxs = find(pdist2(tree(:, 1:3), newPoint) < radius);
    minCost = tree(nearestIdx, 5) + distanceCost3(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    
    for idx = candidateIdxs'
        candidateNode = tree(idx, 1:3);
        if ~isCollision(candidateNode, newPoint, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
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
        if ~isCollision(newPoint, candidateNode, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
            newCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCost < tree(idx, 5)
                tree(idx, 4) = size(tree, 1);  % Update parent
                tree(idx, 5) = newCost;
            end
        end
    end
end

% Cubic spline interpolation
function splinePath = cubicSplineInterpolation(controlPoints, numPointsPerSeg)
    n = size(controlPoints, 1);
    if n <= 2
        splinePath = controlPoints;  % No interpolation needed for few points
        return;
    end
    dim = size(controlPoints, 2);  % Spatial dimension (3 for 3D)
    splinePath = [];
    
    for dimIdx = 1:dim
        y = controlPoints(:, dimIdx);  % Control point values for current dimension
        
        % Calculate parameter t (natural parametrization based on cumulative distance)
        t = zeros(n, 1);
        for i = 2:n
            t(i) = t(i-1) + norm(controlPoints(i, :) - controlPoints(i-1, :));
        end
        t = t / t(end);  % Normalize to [0,1]
        
        % Solve for second derivative vector M (natural boundary conditions)
        h = diff(t);
        b = zeros(n, 1);
        for i = 2:n-1
            b(i) = 6 * ((y(i+1) - y(i))/h(i) - (y(i) - y(i-1))/h(i-1));
        end
        
        % Build tridiagonal matrix A
        A = zeros(n);
        A(1, 1) = 1;  
        A(n, n) = 1;  
        for i = 2:n-1
            A(i, i-1) = h(i-1);
            A(i, i) = 2*(h(i-1) + h(i));
            A(i, i+1) = h(i);
        end
        
        % Solve linear system
        M = A \ b;
        
        % Generate interpolation points
        dimSpline = [];
        for i = 1:n-1
            tSeg = linspace(t(i), t(i+1), numPointsPerSeg);
            for j = 1:numPointsPerSeg
                tau = tSeg(j);
                term1 = (t(i+1)-tau)/h(i) * y(i);
                term2 = (tau-t(i))/h(i) * y(i+1);
                term3 = ((t(i+1)-tau)^3/(6*h(i)) - h(i)*(t(i+1)-tau)/6) * M(i);
                term4 = ((tau-t(i))^3/(6*h(i)) - h(i)*(tau-t(i))/6) * M(i+1);
                dimSpline = [dimSpline; term1 + term2 + term3 + term4];
            end
        end
        
        if isempty(splinePath)
            splinePath = zeros(length(dimSpline), dim);
        end
        splinePath(:, dimIdx) = dimSpline;
    end
    
    % Remove duplicate points
    splinePath = unique(splinePath, 'rows');
end

% Collision detection function
function collision = isCollision(p1, p2, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
    collision = false;
    numChecks = 15;  % Number of points to check along segment
    for k = 0:numChecks
        checkPoint = p1 + k/numChecks*(p2-p1);
        
        % Sphere collision detection
        for i = 1:size(sphereCenters, 1)
            if norm(checkPoint - sphereCenters(i, :)) < radii(i) - 1e-3
                collision = true;
                return;
            end
        end
        
        % Cylinder collision detection
        for i = 1:size(cylinderCenters, 1)
            cylCenterXY = cylinderCenters(i, :);
            cylRadius = cylinderRadii(i);
            cylHeight = cylinderHeights(i);
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight
                if norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3
                    collision = true;
                    return;
                end
            end
        end
    end
end

% Full path collision check
function valid = checkFullPathCollision(path, sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
    valid = true;
    for i = 1:size(path, 1)-1
        if isCollision(path(i, :), path(i+1, :), sphereCenters, radii, cylinderCenters, cylinderRadii, cylinderHeights)
            valid = false;
            return;
        end
    end
end

% Distance calculation
function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);  % Euclidean distance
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
