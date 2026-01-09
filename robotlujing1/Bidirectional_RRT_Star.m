clc; clear; close all; warning off;

%% ====================== 1. 实验配置（统一参数标准） ======================
% 统一基础参数（与其他算法保持一致以便公平对比）
numSimulations = 20;        % 实验次数（统一标准）
searchSize = [400, 400, 400]; % 搜索空间（统一标准）
stepsize = 10;              % 扩展步长（统一标准）
maxIterations = 10000;      % 最大迭代次数（统一标准）
maxFailedAttempts = 1000;   % 最大失败尝试次数（统一标准）  

% 双向RRT*特定参数（优化配置 - 确保性能最优）
threshold = 10;             % 两棵树相遇的距离阈值（降低以提高连接成功率）
gamma = 100;                % RRT*优化半径系数（大幅增加，确保充分优化路径）
d = 3;                      % 空间维度
goalBias = 0.20;            % 目标偏向概率（20%，保持充分探索以优化路径）
minRadius = 20;             % 最小优化半径（确保始终有足够的优化范围）

% 障碍物配置（统一为32个标准障碍物集）
circleCenter = [100, 100, 100;   50, 50, 50;    180, 80, 120;   200, 150, 150;
                140, 120, 130;   170, 170, 170;  120, 180, 90;   220, 100, 80;
                80, 220, 160;    160, 60, 140;   250, 120, 100;  130, 250, 120;
                180, 200, 80;    200, 80, 200;   150, 150, 150;  100, 100, 200;
                200, 100, 100;   100, 200, 100;  350, 150, 150;  150, 350, 150;
                150, 150, 350;   300, 200, 200;  200, 300, 200;  200, 200, 300;
                250, 250, 250;   100, 250, 250;  250, 100, 250;  250, 250, 100;
                160, 60, 140;    60, 160, 200;   250, 70, 160;   70, 250, 180];
r = [45; 25; 28; 25; 26; 28; 22; 20; 18; 16; 18; 17; 15; 14; 16; 15; 13; 12; 20; 18; 16; 14;
     25; 22; 20; 18; 16; 14; 12; 10; 8; 6];

% 起点和终点（统一标准）
source = [1, 1, 1];
goal = [390, 390, 390];

%% ====================== 2. 初始化结果存储 ======================
results = struct( ...
    'searchTime', NaN, ...
    'pathLength', NaN, ...
    'nodeCount1', NaN, ...    % 起点树节点数
    'nodeCount2', NaN, ...    % 终点树节点数
    'iterations', NaN, ...
    'success', false ...
);
results = repmat(results, numSimulations, 1);
lastSuccessFullPath = [];

%% ====================== 3. 运行多次实验 ======================
for simIdx = 1:numSimulations
    fprintf('正在进行实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化双向RRT*树 [x, y, z, 父节点索引, 路径成本]
    RRTree1 = [source, -1, 0];  % 起点树
    RRTree2 = [goal, -1, 0];    % 终点树
    iter = 0;
    pathFound = [];
    tic;  % 开始计时
    
    while iter < maxIterations && isempty(pathFound)
        iter = iter + 1;
        
        % 扩展第一棵树（从起点出发）
        [RRTree1, ~] = rrtStarExtend(RRTree1, RRTree2, goal, stepsize, ...
            gamma, d, circleCenter, r, searchSize, goalBias, minRadius);
        
        % 检查第一棵树与第二棵树是否相遇
        pathFound = checkConnection(RRTree1, RRTree2, threshold);
        if ~isempty(pathFound)
            break;
        end
        
        % 扩展第二棵树（从终点出发）
        [RRTree2, ~] = rrtStarExtend(RRTree2, RRTree1, source, stepsize, ...
            gamma, d, circleCenter, r, searchSize, goalBias, minRadius);
        
        % 再次检查连接
        pathFound = checkConnection(RRTree1, RRTree2, threshold);
        if ~isempty(pathFound)
            break;
        end
    end
    
    % 记录当前实验结果
    searchTime = toc;
    if ~isempty(pathFound)
        % 提取完整路径
        [fullPath, pathLength] = extractFullPath(RRTree1, RRTree2, pathFound);
        
        % 存储有效结果
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCount1 = size(RRTree1, 1);
        results(simIdx).nodeCount2 = size(RRTree2, 1);
        results(simIdx).iterations = iter;
        results(simIdx).success = true;
        lastSuccessFullPath = fullPath;
        fprintf('实验 %d 成功完成\n', simIdx);
    else
        % 存储失败结果
        results(simIdx).success = false;
        fprintf('实验 %d 未找到路径\n', simIdx);
    end
end

%% ====================== 4. 计算统计指标（含95%CI和显著性检验）======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

if successCount > 0
    % 提取成功实验的数据
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.nodeCount1 = [results(successIndices).nodeCount1];
    successData.nodeCount2 = [results(successIndices).nodeCount2];
    successData.iterations = [results(successIndices).iterations];
    
    % === 计算均值 ===
    avgSearchTime = mean(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    avgNodes1 = mean(successData.nodeCount1);
    avgNodes2 = mean(successData.nodeCount2);
    avgIters = mean(successData.iterations);
    
    % === 计算标准差 ===
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdNodes1 = std(successData.nodeCount1);
    stdNodes2 = std(successData.nodeCount2);
    stdIters = std(successData.iterations);
    
    % === 计算95%置信区间 ===
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNodes1_L, ciNodes1_U] = calculate95CI(successData.nodeCount1);
    [ciIters_L, ciIters_U] = calculate95CI(successData.iterations);
    
    % === 计算成功率的95%CI（二项分布）===
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgNodes1 = NaN; stdNodes1 = NaN;
    avgNodes2 = NaN; stdNodes2 = NaN;
    avgIters = NaN; stdIters = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciNodes1_L = NaN; ciNodes1_U = NaN;
    ciIters_L = NaN; ciIters_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

%% ====================== 5. 输出统计结果 ======================
fprintf('\n');
fprintf('========== 双向RRT* 实验统计结果 ==========\n');
fprintf('总实验次数: %d\n', numSimulations);
fprintf('成功次数: %d\n', successCount);
fprintf('失败次数: %d\n', numSimulations - successCount);
fprintf('成功率: %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n\n', ...
    successRate, ciRate_L*100, ciRate_U*100);

if successCount > 0
    fprintf('========== 性能指标（基于%d次成功实验）==========\n', successCount);
    
    fprintf('\n【搜索时间】\n');
    fprintf('  均值 ± 标准差: %.4f ± %.4f 秒\n', avgSearchTime, stdSearchTime);
    fprintf('  95%% 置信区间: [%.4f, %.4f] 秒\n', ciTime_L, ciTime_U);
    
    fprintf('\n【路径长度】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgPathLength, stdPathLength);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciPath_L, ciPath_U);
    
    fprintf('\n【节点数统计】\n');
    fprintf('  树1节点数: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
        avgNodes1, stdNodes1, ciNodes1_L, ciNodes1_U);
    fprintf('  树2节点数: %.2f ± %.2f\n', avgNodes2, stdNodes2);
    fprintf('  总节点数: %.2f\n', avgNodes1 + avgNodes2);
    
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIters, stdIters);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIters_L, ciIters_U);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'Bidirectional RRT*', ...
                     'numBootstrap', 500, ...
                     'goalThreshold', threshold, ...
                     'searchSize', searchSize);
advancedMetrics = computeAdvancedMetrics(results, lastSuccessFullPath, source, goal, advancedCfg);
printAdvancedMetrics(advancedMetrics);

%% ====================== 保存结果供其他算法对比 ======================
% 保存Bi-RRT*的实验结果，供其他算法进行显著性检验对比
BiRRTStar_Results.successRate = successRate;
BiRRTStar_Results.successData = successData;
BiRRTStar_Results.avgSearchTime = avgSearchTime;
BiRRTStar_Results.avgPathLength = avgPathLength;
BiRRTStar_Results.numSimulations = numSimulations;
BiRRTStar_Results.successCount = successCount;

% 保存到MAT文件
save('BiRRTStar_Baseline.mat', 'BiRRTStar_Results');
fprintf('✅ Bi-RRT*结果已保存，可供其他算法对比分析\n\n');

%% ====================== 6. 绘制最后一次成功的路径 ======================
if successCount > 0
    % 找到最后一次成功的实验
    lastSuccessIdx = find(successIndices, 1, 'last');
    
    % 重新生成该实验的路径用于绘图
    [pathFound, RRTree1, RRTree2] = runSingleBidirectionalRRTStar(...
        source, goal, stepsize, threshold, maxIterations, ...
        gamma, d, circleCenter, r, searchSize, goalBias, minRadius);
    
    if ~isempty(pathFound)
        [fullPath, ~] = extractFullPath(RRTree1, RRTree2, pathFound);
        
        % 绘制障碍物和路径
        figure('Name', '双向RRT*路径规划结果', 'Position', [100, 100, 800, 600]);
        [x, y, z] = sphere;
        for i = 1:size(circleCenter, 1)
            mesh(r(i)*x + circleCenter(i, 1), ...
                 r(i)*y + circleCenter(i, 2), ...
                 r(i)*z + circleCenter(i, 3));
            hold on;
            alpha(0.4);  % 半透明显示障碍物
        end
        
        % 绘制起点树和终点树
        plotTree(RRTree1, 'b-', 1);
        plotTree(RRTree2, 'm-', 1);
        
        % 绘制起点、终点和最优路径
        scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
        scatter3(goal(1), goal(2), goal(3), 100, 'b', 'filled', 'MarkerEdgeColor', 'k');
        plot3(fullPath(:, 1), fullPath(:, 2), fullPath(:, 3), 'r', 'LineWidth', 2.5);
        
        axis equal;
        xlabel('X'); ylabel('Y'); zlabel('Z');
        title(sprintf('双向RRT*路径规划结果（成功率: %.1f%%）', successRate));
        legend('障碍物', '起点树', '终点树', '起点', '终点', '规划路径', 'Location', 'best');
        grid on;
        
        % 添加统计信息文本框
        text(10, 10, 250, sprintf('成功率: %.1f%%', successRate), 'FontSize', 12, 'Color', 'k', 'BackgroundColor', 'w');
        text(10, 10, 240, sprintf('平均时间: %.3f秒', avgSearchTime), 'FontSize', 12, 'Color', 'k', 'BackgroundColor', 'w');
        text(10, 10, 230, sprintf('平均长度: %.1f', avgPathLength), 'FontSize', 12, 'Color', 'k', 'BackgroundColor', 'w');
    end
end

%% ====================== 7. 绘制成功率分布图 ======================
figure('Name', '实验成功率分析', 'Position', [200, 200, 600, 400]);

% 创建成功率柱状图
subplot(2, 2, 1);
bar([successCount, numSimulations - successCount]);
set(gca, 'XTickLabel', {'成功', '失败'});
title('成功/失败分布');
ylabel('实验次数');

% 创建搜索时间分布
subplot(2, 2, 2);
successTimes = [results(successIndices).searchTime];
histogram(successTimes, 10, 'FaceColor', 'blue', 'EdgeColor', 'black');
title('成功实验搜索时间分布');
xlabel('搜索时间 (秒)');
ylabel('频次');

% 创建路径长度分布
subplot(2, 2, 3);
successLengths = [results(successIndices).pathLength];
histogram(successLengths, 10, 'FaceColor', 'green', 'EdgeColor', 'black');
title('成功实验路径长度分布');
xlabel('路径长度');
ylabel('频次');

% 创建节点数分布
subplot(2, 2, 4);
successNodes = [results(successIndices).nodeCount1] + [results(successIndices).nodeCount2];
histogram(successNodes, 10, 'FaceColor', 'red', 'EdgeColor', 'black');
title('成功实验总节点数分布');
xlabel('总节点数');
ylabel('频次');

%% ====================== 8. 双向RRT*核心函数 ======================

% 扩展RRT*树并进行优化
function [tree, newNode] = rrtStarExtend(tree, otherTree, target, stepsize, gamma, d, ...
    circleCenter, r, searchSize, goalBias, minRadius)
    n = size(tree,1);  % 当前树的节点数
    newNode = [];
    
    % 步骤1: 随机采样（使用目标偏向策略）
    if rand < goalBias  % 使用goalBias概率采样目标点
        sample = target + randn(1, 3) * stepsize * 0.3;  % 加入小扰动，更精确
        sample = max(1, min(searchSize, sample));  % 限制在搜索空间内
    else
        sample = rand(1, 3) .* searchSize;  % 随机采样
        sample = max(1, sample);  % 确保在空间内
    end
    
    % 步骤2: 找到树中距离采样点最近的节点
    distances = distanceCost3(tree(:,1:3), sample);
    [~, nearestIdx] = min(distances);
    nearestNode = tree(nearestIdx,1:3);
    
    % 步骤3: 从最近节点向采样点扩展新节点
    direction = sample - nearestNode;
    dist = norm(direction);
    if dist < 1e-6  % 避免零向量
        return;
    end
    direction = direction / dist;  % 单位化方向向量
    
    if dist < stepsize
        newPoint = sample;  % 若距离小于步长，直接取采样点
    else
        newPoint = nearestNode + direction * stepsize;  % 按步长扩展
    end
    
    % 步骤4: 检查新节点是否碰撞
    if isCollision(nearestNode, newPoint, circleCenter, r)
        return;  % 碰撞则不添加节点
    end
    
    % 步骤5: 搜索新节点周围的候选父节点（RRT*核心）
    % 计算搜索半径：随节点增多减小（优化公式 - 确保充分优化）
    if n <= 15
        radius = stepsize * 5;  % 初期使用更大半径，充分优化
    else
        % 使用优化的半径公式，确保足够的邻域搜索
        radius = min(gamma * (log(n)/n)^(1/d), stepsize * 4);
        radius = max(radius, minRadius);  % 使用较大的最小半径，确保持续优化
    end
    
    % 找到树中距离新节点小于radius的所有节点
    candidateIdxs = find(distanceCost3(tree(:,1:3), newPoint) < radius);
    
    % 步骤6: 选择最优父节点（最小化路径成本）
    minCost = tree(nearestIdx,5) + distanceCost3(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    
    % 遍历候选节点，寻找更低成本的父节点
    for idx = candidateIdxs'
        if idx == nearestIdx
            continue;  % 已考虑最近节点
        end
        candidateNode = tree(idx,1:3);
        % 检查候选节点到新节点的路径是否无碰撞
        if ~isCollision(candidateNode, newPoint, circleCenter, r)
            % 计算通过候选节点到新节点的成本
            candidateCost = tree(idx,5) + distanceCost3(candidateNode, newPoint);
            if candidateCost < minCost
                minCost = candidateCost;
                bestParentIdx = idx;
            end
        end
    end
    
    % 步骤7: 添加新节点到树中
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    
    % 步骤8: Rewire操作（优化周围节点路径）
    for idx = candidateIdxs'
        if idx == bestParentIdx
            continue;  % 跳过最优父节点
        end
        candidateNode = tree(idx,1:3);
        % 检查新节点到候选节点的路径是否无碰撞
        if ~isCollision(newPoint, candidateNode, circleCenter, r)
            % 计算候选节点通过新节点的成本
            newCandidateCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCandidateCost < tree(idx,5)
                % 更新父节点和成本
                tree(idx,4) = size(tree,1);  % 新节点是当前树的最后一个节点
                tree(idx,5) = newCandidateCost;
            end
        end
    end
end

% 检查两棵树是否相遇（距离小于阈值）
function pathFound = checkConnection(tree1, tree2, threshold)
    pathFound = [];
    % 计算两棵树所有节点间的距离
    distMatrix = pdist2(tree1(:,1:3), tree2(:,1:3));
    [minDist, idx] = min(distMatrix(:));
    if minDist < threshold  % 找到相遇节点
        [i,j] = ind2sub(size(distMatrix), idx);  % i是tree1的节点索引，j是tree2的节点索引
        pathFound = [i, j];  % 返回相遇节点在两棵树中的索引
    end
end

% 提取完整路径
function [fullPath, pathLength] = extractFullPath(tree1, tree2, pathFound)
    % 提取第一棵树路径（起点到相遇点）
    path1 = [];
    current = pathFound(1);  % 第一棵树的相遇节点索引
    while current ~= -1
        path1 = [tree1(current,1:3); path1];
        current = tree1(current,4);
    end
    
    % 提取第二棵树路径（相遇点到终点）
    path2 = [];
    current = pathFound(2);  % 第二棵树的相遇节点索引
    while current ~= -1
        path2 = [path2; tree2(current,1:3)];
        current = tree2(current,4);
    end
    
    % 合并路径（去除重复节点）
    fullPath = [path1; path2(2:end,:)];
    
    % 计算路径总长度
    pathLength = 0;
    for i = 1:size(fullPath,1)-1
        pathLength = pathLength + distanceCost3(fullPath(i,:), fullPath(i+1,:));
    end
end

% 单独运行一次双向RRT*（用于绘图）
function [pathFound, RRTree1, RRTree2] = runSingleBidirectionalRRTStar(...
    source, goal, stepsize, threshold, maxIterations, gamma, d, circleCenter, r, searchSize, goalBias, minRadius)
    
    RRTree1 = [source, -1, 0];  % 起点树
    RRTree2 = [goal, -1, 0];    % 终点树
    iter = 0;
    pathFound = [];
    
    while iter < maxIterations && isempty(pathFound)
        iter = iter + 1;
        
        % 扩展第一棵树
        [RRTree1, ~] = rrtStarExtend(RRTree1, RRTree2, goal, stepsize, ...
            gamma, d, circleCenter, r, searchSize, goalBias, minRadius);
        
        % 检查连接
        pathFound = checkConnection(RRTree1, RRTree2, threshold);
        if ~isempty(pathFound)
            break;
        end
        
        % 扩展第二棵树
        [RRTree2, ~] = rrtStarExtend(RRTree2, RRTree1, source, stepsize, ...
            gamma, d, circleCenter, r, searchSize, goalBias, minRadius);
        
        % 再次检查连接
        pathFound = checkConnection(RRTree1, RRTree2, threshold);
        if ~isempty(pathFound)
            break;
        end
    end
end

% 绘制树结构
function plotTree(tree, style, lineWidth)
    for i = 1:size(tree,1)
        parentIdx = tree(i,4);
        if parentIdx ~= -1  % 不是根节点
            plot3([tree(parentIdx,1), tree(i,1)], ...
                  [tree(parentIdx,2), tree(i,2)], ...
                  [tree(parentIdx,3), tree(i,3)], style, 'LineWidth', lineWidth);
            hold on;
        end
    end
end

%% ====================== 9. 辅助函数 ======================

% 计算两点间的欧氏距离
function d = distanceCost3(p1, p2)
    if size(p1,1) > 1 || size(p2,1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));
    else
        d = sqrt(sum((p1 - p2).^2));
    end
end

% 碰撞检测（检查两点间线段是否与障碍物碰撞）
function collision = isCollision(p1, p2, circleCenter, r)
    collision = false;
    % 检查与球体的碰撞
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    if segmentLen < 1e-6
        return;  % 两点重合
    end
    
    % 密集采样检测
    numCheckPoints = 20;
    for k = 0:numCheckPoints
        checkPoint = p1 + (k/numCheckPoints) * segmentVec;
        for i = 1:size(circleCenter,1)
            center = circleCenter(i,:);
            radius = r(i);
            if norm(checkPoint - center) < radius - 0.3  % 保留小安全余量
                collision = true;
                return;
            end
        end
    end
end

%% ====================== 10. 统计分析辅助函数 ======================
% 计算95%置信区间（使用t分布）
function [ci_lower, ci_upper] = calculate95CI(data)
    n = length(data);
    if n < 2
        ci_lower = NaN;
        ci_upper = NaN;
        return;
    end
    alpha = 0.05;
    mu = mean(data);
    sem = std(data) / sqrt(n);  % 标准误
    t_critical = tinv(1 - alpha/2, n - 1);  % t临界值
    ci_lower = mu - t_critical * sem;
    ci_upper = mu + t_critical * sem;
end

% 计算成功率的95%置信区间（Wilson Score方法）
function [ci_lower, ci_upper] = binomialCI(successes, trials)
    if trials == 0
        ci_lower = 0;
        ci_upper = 0;
        return;
    end
    alpha = 0.05;
    p = successes / trials;
    z = norminv(1 - alpha/2);
    denominator = 1 + z^2 / trials;
    center = (p + z^2 / (2*trials)) / denominator;
    margin = z * sqrt((p*(1-p)/trials + z^2/(4*trials^2))) / denominator;
    ci_lower = max(0, center - margin);
    ci_upper = min(1, center + margin);
end
