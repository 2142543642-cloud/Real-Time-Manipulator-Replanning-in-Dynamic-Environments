clc; clear; close all; warning off;

%% 1. Obstacle Definition and Plotting
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % Sphere centers
r = [50;20;20;15;15];  % Sphere radii
cylinderMatrix = [10,100;40,40];  % Cylinder centers (x,y)
cylinderRMatrix = [10;20];  % Cylinder radii
cylinderHMatrix = [200;150];  % Cylinder heights

% Plot obstacles
figure(1);
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    h = mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    set(h, 'FaceAlpha', 0.3);
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    h = mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    set(h, 'FaceAlpha', 0.3);
    hold on;
end

%% 2. Parameter Setting
source = [10,10,10];  % Start point
goal = [150,150,150];  % Goal point
stepsize = 10;  % Expansion step size
threshold = 10;  % Tree connection threshold
maxIter = 20000;  % Maximum iterations
display = false;  % Real-time display switch（关闭以加快运行）
searchSize = [200,200,200];  % Search space range
numRuns = 30;  % 运行次数用于统计分析

%% 2.5 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
clippedPathLengths = zeros(numRuns, 1);
splinePathLengths = zeros(numRuns, 1);
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % Bidirectional Tree Initialization and Sampling Statistics
    % Tree structure: [x, y, z, parent index]
    RRTree1 = [source, -1];  % Start tree (remove RRT* cost term)
    RRTree2 = [goal, -1];    % Goal tree (remove RRT* cost term)
    iter = 0;
    pathFound = [];

    % Sampling statistics variables
    totalSamples = 0;       % Total sampled points
    validSamples = 0;       % Valid sampled points
    sampleHistory = [];     % Sampled points history

    % Plot start and goal points - 仅第一次运行
    if runIdx == 1
        scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
        scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
        hold on;
    end

%% 4. Bidirectional RRT Main Loop (Remove RRT* Optimization)
tic;
while iter < maxIter && isempty(pathFound)
    iter = iter + 1;
    
    % Expand first tree (start tree)
    [RRTree1, newNode1, samples1] = rrtExtend(RRTree1, RRTree2, goal, stepsize, ...
        circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples1.total;
    validSamples = validSamples + samples1.valid;
    if samples1.total > 0
        sampleHistory = [sampleHistory; samples1.point];
    end
    
    % Visualize tree 1 expansion
    if ~isempty(newNode1) && display
        plot3([RRTree1(newNode1(4),1); newNode1(1)], ...
              [RRTree1(newNode1(4),2); newNode1(2)], ...
              [RRTree1(newNode1(4),3); newNode1(3)], 'b-', 'LineWidth', 1);
    end
    
    % Check connection
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    % Expand second tree (goal tree)
    [RRTree2, newNode2, samples2] = rrtExtend(RRTree2, RRTree1, source, stepsize, ...
        circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + samples2.total;
    validSamples = validSamples + samples2.valid;
    if samples2.total > 0
        sampleHistory = [sampleHistory; samples2.point];
    end
    
    % Visualize tree 2 expansion
    if ~isempty(newNode2) && display
        plot3([RRTree2(newNode2(4),1); newNode2(1)], ...
              [RRTree2(newNode2(4),2); newNode2(2)], ...
              [RRTree2(newNode2(4),3); newNode2(3)], 'r-', 'LineWidth', 1);
    end
    
    % Check connection
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. Path Extraction and Optimization
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        clippedPathLengths(runIdx) = NaN;
        splinePathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % Extract raw path
    path1 = [];
    current = pathFound(1);  % Meeting node in tree 1
    while current ~= -1
        path1 = [RRTree1(current,1:3); path1];
        current = RRTree1(current,4);
    end

    path2 = [];
    current = pathFound(2);  % Meeting node in tree 2
    while current ~= -1
        path2 = [path2; RRTree2(current,1:3)];
        current = RRTree2(current,4);
    end
    rawPath = [path1; path2(2:end,:)];  % Merge paths (remove duplication)

    % Greedy path clipping
    clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix);

    % Cubic spline interpolation for path smoothing (reduced density to avoid path inflation)
    splinePath = cubicSplineInterpolation(clippedPath, 5);  % 5 interpolation points per segment

    % Verify collision-free of smoothed path
    if ~checkFullPathCollision(splinePath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        splinePath = clippedPath;  % Fallback to clipped path
    end
    
    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    clippedPathLengths(runIdx) = calculatePathLength(clippedPath);
    splinePathLengths(runIdx) = calculatePathLength(splinePath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalClippedPath = clippedPath;
        finalSplinePath = splinePath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 (RRT + 贪心剪裁 + 样条) ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validClippedPathLengths = clippedPathLengths(~isnan(clippedPathLengths));
validSplinePathLengths = splinePathLengths(~isnan(splinePathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值和标准差
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanClippedPathLength = mean(validClippedPathLengths);
meanSplinePathLength = mean(validSplinePathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdClippedPathLength = std(validClippedPathLengths);
stdSplinePathLength = std(validSplinePathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间
alpha_level = 0.05;
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validClippedPathLengths);
n4 = length(validSplinePathLengths);
n5 = length(validSamplingEfficiency);

ci95_planningTime = tinv(1-alpha_level/2, max(n1-1,1)) * stdPlanningTime / sqrt(n1);
ci95_pathLength = tinv(1-alpha_level/2, max(n2-1,1)) * stdPathLength / sqrt(n2);
ci95_clippedPathLength = tinv(1-alpha_level/2, max(n3-1,1)) * stdClippedPathLength / sqrt(n3);
ci95_splinePathLength = tinv(1-alpha_level/2, max(n4-1,1)) * stdSplinePathLength / sqrt(n4);
ci95_samplingEfficiency = tinv(1-alpha_level/2, max(n5-1,1)) * stdSamplingEfficiency / sqrt(n5);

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
    meanClippedPathLength, ci95_clippedPathLength, ...
    meanClippedPathLength - ci95_clippedPathLength, meanClippedPathLength + ci95_clippedPathLength);

fprintf('\n样条平滑路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanSplinePathLength, ci95_splinePathLength, ...
    meanSplinePathLength - ci95_splinePathLength, meanSplinePathLength + ci95_splinePathLength);

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用（RRT基础版系列）
save('results_rrt_fusion.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validClippedPathLengths', 'validSplinePathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他RRT基础版方法对比
fprintf('\n========== 显著性检验 (RRT基础版系列) ==========\n');
fprintf('本方法：贪心+样条融合\n\n');

% 检查是否有其他RRT方法数据（如果没有就提示）
fprintf('【最终路径长度对比】\n');
fprintf('本方法 (融合-样条路径): 均值=%.2f\n', meanSplinePathLength);
fprintf('  优化效果: 原始=%.2f → 剪裁=%.2f → 样条=%.2f\n', ...
    meanPathLength, meanClippedPathLength, meanSplinePathLength);

deltaClip = meanPathLength - meanClippedPathLength;
pctClip = deltaClip / meanPathLength * 100;
deltaSpline = meanPathLength - meanSplinePathLength;
pctSpline = deltaSpline / meanPathLength * 100;

fprintf('\n【内部优化分析】\n');
fprintf('  贪心剪裁效果: Δ=%.2f(%.1f%% 缩短)\n', deltaClip, pctClip);
fprintf('  样条平滑效果: Δ=%.2f(%.1f%% 总缩短)\n', deltaSpline, pctSpline);

fprintf('\n提示：RRT基础版为独立算法，暂无同系列对比方法\n');
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3 n4 n5;

%% 6. Final Visualization
figure(2);
% Redraw obstacles
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    h = mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    set(h, 'FaceAlpha', 0.3);
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    h = mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    set(h, 'FaceAlpha', 0.3);
    hold on;
end

% Plot sampled points and paths
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k--', 'LineWidth', 1.5);  % Raw path
plot3(finalClippedPath(:,1), finalClippedPath(:,2), finalClippedPath(:,3), 'b-', 'LineWidth', 1.5);  % Clipped path
plot3(finalSplinePath(:,1), finalSplinePath(:,2), finalSplinePath(:,3), 'r-', 'LineWidth', 2);  % Smoothed path

% Keep title (translated to English), remove legend and text (with numbers/text)
title('Bidirectional RRT Path Optimization Result (Greedy Clipping + Cubic Spline)');
axis tight;
box on;

%% 7. 统计数据可视化
figure(3);
set(gcf, 'Position', [100, 100, 1400, 900]);

subplot(2, 3, 1);
histogram(validPlanningTimes, 15, 'FaceColor', [0.2, 0.6, 0.8]);
hold on;
xline(meanPlanningTime, 'r-', 'LineWidth', 2);
xline(meanPlanningTime - ci95_planningTime, 'r--', 'LineWidth', 1.5);
xline(meanPlanningTime + ci95_planningTime, 'r--', 'LineWidth', 1.5);
xlabel('规划时间 (秒)'); ylabel('频次');
title(sprintf('规划时间分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPlanningTime, meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime));
grid on;

subplot(2, 3, 2);
histogram(validPathLengths, 15, 'FaceColor', [0.8, 0.4, 0.2]);
hold on;
xline(meanPathLength, 'r-', 'LineWidth', 2);
xline(meanPathLength - ci95_pathLength, 'r--', 'LineWidth', 1.5);
xline(meanPathLength + ci95_pathLength, 'r--', 'LineWidth', 1.5);
xlabel('路径长度'); ylabel('频次');
title(sprintf('原始路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPathLength, meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength));
grid on;

subplot(2, 3, 3);
histogram(validClippedPathLengths, 15, 'FaceColor', [0.4, 0.8, 0.4]);
hold on;
xline(meanClippedPathLength, 'r-', 'LineWidth', 2);
xline(meanClippedPathLength - ci95_clippedPathLength, 'r--', 'LineWidth', 1.5);
xline(meanClippedPathLength + ci95_clippedPathLength, 'r--', 'LineWidth', 1.5);
xlabel('剪裁路径长度'); ylabel('频次');
title(sprintf('剪裁路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanClippedPathLength, meanClippedPathLength - ci95_clippedPathLength, meanClippedPathLength + ci95_clippedPathLength));
grid on;

subplot(2, 3, 4);
histogram(validSplinePathLengths, 15, 'FaceColor', [0.8, 0.6, 0.8]);
hold on;
xline(meanSplinePathLength, 'r-', 'LineWidth', 2);
xline(meanSplinePathLength - ci95_splinePathLength, 'r--', 'LineWidth', 1.5);
xline(meanSplinePathLength + ci95_splinePathLength, 'r--', 'LineWidth', 1.5);
xlabel('样条路径长度'); ylabel('频次');
title(sprintf('样条路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanSplinePathLength, meanSplinePathLength - ci95_splinePathLength, meanSplinePathLength + ci95_splinePathLength));
grid on;

subplot(2, 3, 5);
histogram(validSamplingEfficiency, 15, 'FaceColor', [0.6, 0.4, 0.8]);
hold on;
xline(meanSamplingEfficiency, 'r-', 'LineWidth', 2);
xline(meanSamplingEfficiency - ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xline(meanSamplingEfficiency + ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xlabel('采样效率 (%)'); ylabel('频次');
title(sprintf('采样效率分布\n均值=%.2f%%, 95%%CI=[%.2f%%, %.2f%%]', ...
    meanSamplingEfficiency, meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency));
grid on;

sgtitle(sprintf('RRT + 贪心剪裁 + 样条算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. Core Function Definitions (Modified to RRT)
% RRT Expansion Function (Remove RRT* Optimization Steps)
function [tree, newNode, samples] = rrtExtend(tree, otherTree, target, stepsize, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    n = size(tree,1);
    newNode = [];
    samples = struct('total', 1, 'valid', 0, 'point', []);
    
    % Sampling strategy (10% bias to target)
    if rand < 0.1
        sample = target;
    else
        sample = [rand*searchSize(1), rand*searchSize(2), rand*searchSize(3)];
    end
    samples.point = sample;
    
    % Nearest node search (only find nearest node, no RRT* radius search)
    [~, nearestIdx] = min(pdist2(tree(:,1:3), sample));
    nearestNode = tree(nearestIdx,1:3);
    
    % New node generation
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < eps, return; end  % Invalid direction vector
    newPoint = nearestNode + (dir/dist)*min(stepsize, dist);  % Limit step size
    
    % Collision detection
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;
    end
    
    % Add new node (no RRT* optimal parent selection and Rewire)
    newNode = [newPoint, nearestIdx];  % Only record parent index, no cost term
    tree = [tree; newNode];
    samples.valid = 1;
end

% Greedy Path Clipping Algorithm
function clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    clippedPath = rawPath(1,:);  % Start point as initial node
    currentIdx = 1;
    n = size(rawPath,1);
    
    while currentIdx < n
        % Try maximum jump (from current node to goal)
        for i = n:-1:currentIdx+1
            % Check if segment from current node to i-th node is collision-free
            if ~isCollision(rawPath(currentIdx,:), rawPath(i,:), circleCenter, r, ...
                    cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
                clippedPath = [clippedPath; rawPath(i,:)];  % Direct connection
                currentIdx = i;  % Jump to i-th node
                break;
            end
        end
        % Move forward sequentially if jump fails (prevent infinite loop)
        if currentIdx == size(clippedPath,1)
            currentIdx = currentIdx + 1;
            if currentIdx <= n  % Prevent out of bounds
                clippedPath = [clippedPath; rawPath(currentIdx,:)];
            else
                break;
            end
        end
    end
end
% Cubic Spline Interpolation
function splinePath = cubicSplineInterpolation(controlPoints, numPointsPerSeg)
    n = size(controlPoints,1);
    if n <= 2
        splinePath = controlPoints;  % Too few nodes, no interpolation needed
        return;
    end
    dim = size(controlPoints,2);  % Spatial dimension (3 for 3D)
    splinePath = [];
    
    % Separate cubic spline interpolation for each dimension (x, y, z)
    for dimIdx = 1:dim
        % 1. Extract data of current dimension
        y = controlPoints(:, dimIdx);
        
        % 2. Calculate parameter t (normalized cumulative distance)
        t = zeros(n,1);
        for i = 2:n
            % Distance-based parameterization
            t(i) = t(i-1) + norm(controlPoints(i,:) - controlPoints(i-1,:));
        end
        t = t / t(end);  % Normalize to [0,1]
        
        % 3. Solve second derivative (natural boundary condition: M(1)=M(n)=0)
        h = diff(t);  % Step size
        b = zeros(n,1);  % Right-hand side vector (scalar)
        
        % Fill right-hand side vector b (current dimension only)
        for i = 2:n-1
            b(i) = 6 * ((y(i+1) - y(i))/h(i) - (y(i) - y(i-1))/h(i-1));
        end
        
        % Construct tridiagonal matrix A
        A = zeros(n);
        A(1,1) = 1; A(n,n) = 1;  % Natural boundary (second derivative = 0)
        for i = 2:n-1
            A(i,i-1) = h(i-1);
            A(i,i) = 2*(h(i-1) + h(i));
            A(i,i+1) = h(i);
        end
        
        % Solve second derivative M
        M = A \ b;
        
        % 4. Generate interpolation points for current dimension
        dimSpline = [];
        for i = 1:n-1
            tSeg = linspace(t(i), t(i+1), numPointsPerSeg);  % Parameters of current segment
            for j = 1:numPointsPerSeg
                tau = tSeg(j);
                % Cubic spline formula (current dimension)
                term1 = (t(i+1)-tau)/h(i) * y(i);
                term2 = (tau-t(i))/h(i) * y(i+1);
                term3 = ((t(i+1)-tau)^3/(6*h(i)) - h(i)*(t(i+1)-tau)/6) * M(i);
                term4 = ((tau-t(i))^3/(6*h(i)) - h(i)*(tau-t(i))/6) * M(i+1);
                dimSpline = [dimSpline; term1 + term2 + term3 + term4];
            end
        end
        
        % Store interpolation result of current dimension
        if isempty(splinePath)
            splinePath = zeros(length(dimSpline), dim);
        end
        splinePath(:, dimIdx) = dimSpline;
    end
    
    % Remove duplicate points
    splinePath = unique(splinePath, 'rows');
end
% Collision Detection Function
function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    numCheck = 15;  % Number of check points for segment collision
    for k = 0:numCheck
        checkPoint = p1 + k/numCheck*(p2-p1);
        
        % Sphere collision detection
        for i = 1:size(circleCenter,1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 1e-3
                collision = true;
                return;
            end
        end
        
        % Cylinder collision detection
        for i = 1:size(cylinderMatrix,1)
            cylCenterXY = cylinderMatrix(i,:);
            cylRadius = cylinderRMatrix(i);
            cylHeight = cylinderHMatrix(i);
            % Check if point is within cylinder height range
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight
                % Check radial collision
                if norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3
                    collision = true;
                    return;
                end
            end
        end
    end
end

% Full Path Collision Check
function valid = checkFullPathCollision(path, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    valid = true;
    % Check collision for each segment in the path
    for i = 1:size(path,1)-1
        if isCollision(path(i,:), path(i+1,:), circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            valid = false;
            return;
        end
    end
end

% Distance Calculation
function d = distanceCost3(p1, p2)
    % Euclidean distance between two 3D points
    d = norm(p1 - p2);
end

% Tree Connection Check
function pathFound = checkConnection(tree1, tree2, threshold)
    pathFound = [];
    % Calculate distance matrix between two trees
    distMatrix = pdist2(tree1(:,1:3), tree2(:,1:3));
    % Find minimum distance and its index
    [minDist, idx] = min(distMatrix(:));
    % Connect if minimum distance is less than threshold
    if minDist < threshold
        [i,j] = ind2sub(size(distMatrix), idx);
        pathFound = [i, j];  % Return indices of connected nodes (tree1, tree2)
    end
end

% Calculate total path length
function length = calculatePathLength(path)
    length = 0;
    for i = 1:size(path, 1)-1
        length = length + norm(path(i+1, :) - path(i, :));
    end
end

% 显著性标签辅助函数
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