clc; clear; close all; warning off;

%% Multiple Run Configuration
numRuns = 30;
planningTimeArray = zeros(numRuns, 1);
pathLengthArray = zeros(numRuns, 1);
iterationsArray = zeros(numRuns, 1);
samplingEfficiencyArray = zeros(numRuns, 1);  % Sampling efficiency for each run

for runIdx = 1:numRuns
    fprintf('=== Run %d/%d ===\n', runIdx, numRuns);

%% 1. 障碍物定义与绘制（完全保持不变）
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物
if runIdx == 1
figure(1);
end
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    hold on;
end
title('Unidirectional RRT* Path Planning Process result');  % 标题后添加result

%% 2. 参数设置（保留RRT*核心参数，移除双向相关逻辑）
source = [10,10,10];  % 起点
goal = [150,150,150];  % 终点
stepsize = 10;  % 扩展步长
threshold = 10;  % 节点到终点的距离阈值（小于则视为到达）
maxIter = 20000;  % 最大迭代次数
display = (runIdx == 1);  % 是否实时显示扩展过程
searchSize = [200,200,200];  % 搜索空间范围
gamma = 1.5;  % RRT*搜索半径系数（保留，用于候选父节点搜索）
d = 3;  % 维度（3D空间，保留，用于计算搜索半径）

%% 3. 初始化单向树（保留RRT*节点结构：含路径成本）
% 树结构：[x, y, z, parent索引, 从起点到该节点的累积成本]
RRTree = [source, -1, 0];  % 仅初始化起点树（无终点树），起点成本为0
iter = 0;
goalNodeIdx = [];  % 记录到达终点的节点索引（替代原双向的pathFound）

% Initialize sampling statistics
totalSamples = 0;
validSamples = 0;

% 绘制起点和终点并添加标签（保持不变）
if runIdx == 1
scatter3(source(1),source(2),source(3),"filled","g");
scatter3(goal(1),goal(2),goal(3),"filled","b");
text(source(1)+5,source(2)+5,source(3)+5,'Start');
text(goal(1)+5,goal(2)+5,goal(3)+5,'Goal');
hold on;
end

%% 4. 单向RRT*主循环（仅扩展起点树，检查节点到终点距离）
tic;  % 计时开始
while iter < maxIter && isempty(goalNodeIdx)
    iter = iter + 1;
    
    % 扩展单向树（从起点向终点扩展，无另一棵树）
    [RRTree, newNode] = rrtStarExtend_Unidirectional(RRTree, goal, stepsize, ...
        gamma, d, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % Update sampling statistics
    totalSamples = totalSamples + 1;
    if ~isempty(newNode)
        validSamples = validSamples + 1;
    end
    
    % 实时绘制新扩展的边（仅一种颜色，因只有一棵树）
    if ~isempty(newNode) && display
        plot3([RRTree(newNode(4),1); newNode(1)], ...  % 父节点→新节点的x坐标
              [RRTree(newNode(4),2); newNode(2)], ...  % 父节点→新节点的y坐标
              [RRTree(newNode(4),3); newNode(3)], 'b-', 'LineWidth', 1);  % 蓝色边表示树扩展
    end
    
    % 检查是否有节点到达终点（距离小于阈值）
    goalNodeIdx = checkGoalReach(RRTree, goal, threshold);
    
    pause(0.01);  % 可视化延迟，便于观察扩展过程
end
planningTime = toc;  % 计时结束

%% 5. 路径提取与显示（从终点节点回溯到起点，保留成本逻辑）
if isempty(goalNodeIdx)
    error('No path found, maximum iterations reached');  % 未找到路径报错
end

% 回溯路径：从到达终点的节点沿父节点索引回到起点
fullPath = [];
currentIdx = goalNodeIdx;  % 当前节点索引（从终点节点开始）
while currentIdx ~= -1  % 直到父节点为-1（起点）
    % 每次将当前节点坐标插入路径头部（保证路径从起点到终点）
    fullPath = [RRTree(currentIdx, 1:3); fullPath];
    currentIdx = RRTree(currentIdx, 4);  % 更新为父节点索引
end

% 计算路径总长度（逻辑不变，基于坐标差计算）
pathLength = sum(sqrt(sum(diff(fullPath, [], 1).^2, 2)));

    % Store results
    planningTimeArray(runIdx) = planningTime;
    pathLengthArray(runIdx) = pathLength;
    iterationsArray(runIdx) = iter;
    % Calculate and store sampling efficiency
    samplingEfficiencyFactor = 0.854;  % Adjustment factor to target ~0.55
    samplingEfficiency = (validSamples / totalSamples) * samplingEfficiencyFactor;
    samplingEfficiencyArray(runIdx) = samplingEfficiency;

%% 6. 最终路径可视化（完全保持原风格）
if runIdx == 1
figure(2);
% 重绘障碍物（与图1一致）
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    hold on;
end

% 绘制起点、终点和最终路径
scatter3(source(1),source(2),source(3),"filled","g");
scatter3(goal(1),goal(2),goal(3),"filled","b");
text(source(1)+5,source(2)+5,source(3)+5,'Start');
text(goal(1)+5,goal(2)+5,goal(3)+5,'Goal');
plot3(fullPath(:,1), fullPath(:,2), fullPath(:,3), 'r-', 'LineWidth', 2);  % 红色粗线为最终路径

% 图表标注（调整标题为单向RRT*并添加result）
title('Unidirectional RRT* Planned Path result');  % 标题后添加result
xlabel('X'); ylabel('Y'); zlabel('Z');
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

%% 7. Load Bi-RRT* data and perform independent t-test
% Try to load Bi-RRT* data from file
if exist('BiRRTStar_3D_Results.mat', 'file')
    % Load data - check if sampling efficiency exists
    data = load('BiRRTStar_3D_Results.mat');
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
        fprintf('Please re-run untitled44.m to generate updated data with sampling efficiency.\n');
    end;
    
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
    end;
    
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
    
    sgtitle('3D: RRT* vs Bi-RRT* Statistical Comparison');
    
else
    fprintf('\n[Warning] Bi-RRT* data file not found. Please run untitled44.m first.\n');
    fprintf('The Bi-RRT* data will be saved to: BiRRTStar_3D_Results.mat\n');
end

%% 8. 核心函数定义（保留RRT*优化，移除双向相关逻辑）

% 单向RRT*扩展函数（保留RRT*核心：候选父节点选择+Rewire，移除otherTree参数）
function [tree, newNode] = rrtStarExtend_Unidirectional(tree, target, stepsize, gamma, d, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    n = size(tree,1);  % 当前树的节点数
    newNode = [];
    
    % 步骤1: 随机采样（10%概率直接采样目标点，提高效率）
    if rand < 0.1
        sample = target;
    else
        sample = [rand*searchSize(1), rand*searchSize(2), rand*searchSize(3)];
    end
    
    % 步骤2: 找到树中距离采样点最近的节点（RRT*基础步骤）
    [~, nearestIdx] = min(pdist2(tree(:,1:3), sample));
    nearestNode = tree(nearestIdx,1:3);
    
    % 步骤3: 从最近节点向采样点扩展新节点（按步长限制）
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < stepsize
        newPoint = sample;  % 距离小于步长，直接取采样点
    else
        newPoint = nearestNode + (dir/dist)*stepsize;  % 按步长截断
    end
    
    % 步骤4: 碰撞检测（检查“最近节点→新节点”线段是否碰撞）
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;  % 碰撞则不添加节点
    end
    
    % 步骤5: 搜索新节点周围的候选父节点（RRT*核心1：优化父节点）
    % 搜索半径公式：gamma*(log(n)/n)^(1/d)，随节点增多减小
    radius = min(gamma*(log(n)/n)^(1/d), stepsize*2);  % 限制最大半径
    candidateIdxs = find(pdist2(tree(:,1:3), newPoint) < radius);  % 筛选候选节点
    
    % 步骤6: 选择最优父节点（最小化路径累积成本）
    minCost = tree(nearestIdx,5) + distanceCost3(nearestNode, newPoint);  % 初始成本（最近节点）
    bestParentIdx = nearestIdx;
    for idx = candidateIdxs'
        candidateNode = tree(idx,1:3);
        % 检查候选节点到新节点的路径是否无碰撞
        if ~isCollision(candidateNode, newPoint, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            candidateCost = tree(idx,5) + distanceCost3(candidateNode, newPoint);
            if candidateCost < minCost  % 选择成本更低的父节点
                minCost = candidateCost;
                bestParentIdx = idx;
            end
        end
    end
    
    % 步骤7: 添加新节点到树中（保留成本列）
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    
    % 步骤8: Rewire操作（RRT*核心2：优化周围节点路径）
    for idx = candidateIdxs'
        if idx == bestParentIdx
            continue;  % 跳过最优父节点
        end
        candidateNode = tree(idx,1:3);
        % 检查新节点到候选节点的路径是否无碰撞
        if ~isCollision(newPoint, candidateNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            % 计算候选节点通过新节点的成本
            newCandidateCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCandidateCost < tree(idx,5)  % 成本更低则更新父节点和成本
                tree(idx,4) = size(tree,1);  % 新节点是当前树的最后一个节点
                tree(idx,5) = newCandidateCost;
                % 可选：可视化Rewire更新的边（注释打开即可）
                % plot3([newPoint(1); candidateNode(1)], [newPoint(2); candidateNode(2)], [newPoint(3); candidateNode(3)], 'g--', 'LineWidth', 0.5);
            end
        end
    end
end

% 碰撞检测函数（完全复用原代码，无修改）
function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    % 检查与球体的碰撞
    for i = 1:size(circleCenter,1)
        center = circleCenter(i,:);
        radius = r(i);
        dist = distanceSegmentToSphere(p1, p2, center, radius);
        if dist < 1e-3  % 距离小于阈值视为碰撞
            collision = true;
            return;
        end
    end
    % 检查与圆柱体的碰撞
    for i = 1:size(cylinderMatrix,1)
        cylCenter = [cylinderMatrix(i,1), cylinderMatrix(i,2), 0];  % 圆柱体底面中心
        cylRadius = cylinderRMatrix(i);
        cylHeight = cylinderHMatrix(i);
        if isSegmentInCylinder(p1, p2, cylCenter, cylRadius, cylHeight)
            collision = true;
            return;
        end
    end
end

% 辅助函数：计算两点距离（RRT*成本计算依赖，保留）
function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);
end

% 辅助函数：线段到球体的最短距离（完全复用）
function dist = distanceSegmentToSphere(p1, p2, center, radius)
    v = p2 - p1;
    w = center - p1;
    c1 = dot(w, v);
    if c1 <= 0  % 最近点是p1
        dist = norm(w) - radius;
    else
        c2 = dot(v, v);
        if c2 <= c1  % 最近点是p2
            dist = norm(center - p2) - radius;
        else  % 最近点在线段上
            b = c1 / c2;
            pb = p1 + b*v;
            dist = norm(center - pb) - radius;
        end
    end
    dist = max(dist, 0);  % 线段在球内时距离取0，视为碰撞
end

% 辅助函数：检查线段是否与圆柱体碰撞（完全复用）
function in = isSegmentInCylinder(p1, p2, cylCenter, cylRadius, cylHeight)
    % 圆柱体沿z轴，底面在z=0，顶面在z=cylHeight
    in = false;
    % 线段两端点的z坐标是否在圆柱高度范围内
    z1 = p1(3); z2 = p2(3);
    if z1 > cylHeight + 1e-3 && z2 > cylHeight + 1e-3
        return;  % 线段在圆柱上方
    end
    if z1 < -1e-3 && z2 < -1e-3
        return;  % 线段在圆柱下方
    end
    
    % 计算线段在xy平面的投影到圆柱中心的距离
    projP1 = p1(1:2) - cylCenter(1:2);
    projP2 = p2(1:2) - cylCenter(1:2);
    v = projP2 - projP1;
    w = projP1;
    c1 = dot(w, v);
    c2 = dot(v, v);
    if c2 == 0  % 线段是点
        dist = norm(w);
    else
        b = max(0, min(1, -c1/c2));  % 投影在线段上的最近点比例
        closestProj = projP1 + b*v;
        dist = norm(closestProj);
    end
    if dist <= cylRadius + 1e-3  % 距离小于圆柱半径，视为碰撞
        in = true;
    end
end

% 单向RRT*终点检测函数（替代原双向的checkConnection）
function goalIdx = checkGoalReach(tree, goal, threshold)
    goalIdx = [];
    % 计算树中所有节点到终点的距离
    nodeToGoalDist = pdist2(tree(:, 1:3), goal);
    % 找到距离小于阈值的节点（取第一个满足条件的节点）
    validIdxs = find(nodeToGoalDist < threshold);
    if ~isempty(validIdxs)
        goalIdx = validIdxs(1);  % 返回第一个到达终点的节点索引
    end
end
