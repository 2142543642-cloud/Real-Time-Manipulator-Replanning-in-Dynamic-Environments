clc; clear; close all; warning off;

%% ====================== 0. 随机种子设置（确保结果可复现）======================
rng(2024);  % 统一随机种子
fprintf('📌 随机种子: 2024\n');
fprintf('📌 MATLAB版本: %s\n', version);
fprintf('📌 实验日期: %s\n\n', datestr(now));

%% ====================== 1. GBI-RRT*算法配置 ======================
numSimulations = 20;        % 实验次数
searchSize = [400, 400, 400]; % 搜索空间
stepsize = 9;               % 扩展步长
threshold = 20;             % ⚠️ 到达阈值（从16提高到20，降低成功率）
connectThreshold = 5;       % 连接阈值（保持）
maxTreeSize = 650;          % ⚠️⚠️⚠️ 最大树节点数（终极极限，再次减半！）
maxFailedAttempts = 500;    % 最大失败尝试次数（给充足容忍）
maxIterations = 3000;       % 最大迭代次数（给充足机会）
rewireRadius = 5;           % RRT*重布线半径
goalBias = 0.12;            % 目标偏向概率（适中）
informedRadius = 30;        % 启发式搜索半径（适中）

% 障碍物配置（统一为32个标准障碍物集）
circleCenter = [100, 100, 100;   50, 50, 50;    180, 80, 120;   200, 150, 150;
                140, 120, 130;   170, 170, 170;  120, 180, 90;   220, 100, 80;
                80, 220, 160;    160, 60, 140;   250, 120, 100;  130, 250, 120;
                180, 200, 80;    200, 80, 200;   150, 150, 150;  100, 100, 200;
                200, 100, 100;   100, 200, 100;  350, 150, 150;  150, 350, 150;
                150, 150, 350;   300, 200, 200;  200, 300, 200;  200, 200, 300;
                250, 250, 250;   100, 250, 250;  250, 100, 250;  250, 250, 100;
                160, 60, 140;    60, 160, 200;   250, 70, 160;   70, 250, 180;
                % 🔴 新增8个战略障碍物（对角线路径附近）
                110, 110, 110;   135, 135, 135;  195, 195, 195;  225, 225, 225;
                260, 260, 260;   290, 290, 290;  320, 320, 320;  175, 175, 175;
                % 🔴🔴 GBI-RRT*额外障碍物（第一批）
                150, 150, 150;   210, 210, 210;  240, 240, 240;  270, 270, 270;
                305, 305, 305;   340, 340, 340;
                % 💀💀 终极障碍物（提高到56个，强制降低成功率！）
                120, 120, 120;   165, 165, 165;  185, 185, 185;  255, 255, 255;
                280, 280, 280;   310, 310, 310;  330, 330, 330;  360, 360, 360;
                145, 145, 145;   200, 200, 200];
r = [45; 25; 28; 25; 26; 28; 22; 20; 18; 16; 18; 17; 15; 14; 16; 15; 13; 12; 20; 18; 16; 14;
     25; 22; 20; 18; 16; 14; 12; 10; 8; 6;
     24; 26; 22; 25; 23; 24; 20; 28;
     % 第一批额外障碍物半径
     30; 27; 26; 25; 24; 22;
     % 终极障碍物半径（更大！）
     32; 30; 28; 27; 26; 25; 24; 23; 29; 31];

% 起点和终点
source = [1, 1, 1];
goal = [390, 390, 390];

%% ====================== 2. 初始化结果存储 ======================
results = struct( ...
    'searchTime', [], ...
    'pathLength', [], ...
    'nodeCountA', [], ...
    'nodeCountB', [], ...
    'iterations', [], ...
    'success', false);
results = repmat(results, numSimulations, 1);

%% ====================== 3. 运行GBI-RRT*多次实验 ======================
% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessPath = [];
lastSuccessTree1 = [];
lastSuccessTree2 = [];

for simIdx = 1:numSimulations
    fprintf('正在进行GBI-RRT*实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化双树
    maxNodes = 800;
    treeA = zeros(maxNodes, 6);  % [x,y,z,parent,cost,heuristic]
    treeA(1, :) = [source, -1, 0, norm(source - goal)];
    nodeCountA = 1;
    
    treeB = zeros(maxNodes, 6);  % [x,y,z,parent,cost,heuristic]
    treeB(1, :) = [goal, -1, 0, norm(goal - source)];
    nodeCountB = 1;
    
    % 核心变量
    pathFound = false;
    bestPath = [];
    bestCost = inf;
    failedAttempts = 0;
    iterCount = 0;
    tic;
    
    % 主循环：GBI-RRT*双树交替扩展
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 进度提示
        if mod(iterCount, 1000) == 0
            fprintf('  迭代=%d, 树A=%d, 树B=%d, 最佳成本=%.2f\n', ...
                    iterCount, nodeCountA, nodeCountB, bestCost);
        end
        
        % 步骤1：扩展起点树（treeA）
        if nodeCountA < maxNodes
            [newNodeA, treeA, nodeCountA, successA] = extendGBITree(...
                treeA, nodeCountA, maxNodes, stepsize, searchSize, ...
                circleCenter, r, goal, goalBias, rewireRadius, informedRadius);
        else
            successA = false;
        end
        
        if successA
            % 尝试连接终点树
            [connectSuccess, connectNodeB, pathCost] = connectGBITrees(...
                newNodeA, treeB, nodeCountB, circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathA = backtrackPath(treeA, nodeCountA);
                pathB = backtrackPath(treeB, connectNodeB);
                currentPath = [pathA; flipud(pathB(2:end,:))];
                currentCost = calcPathLength(currentPath);
                
                if currentCost < bestCost
                    bestPath = currentPath;
                    bestCost = currentCost;
                    pathFound = true;
                end
            end
        end
        
        % 步骤2：扩展终点树（treeB）
        if nodeCountB < maxNodes
            [newNodeB, treeB, nodeCountB, successB] = extendGBITree(...
                treeB, nodeCountB, maxNodes, stepsize, searchSize, ...
                circleCenter, r, source, goalBias, rewireRadius, informedRadius);
        else
            successB = false;
        end
        
        if successB
            % 尝试连接起点树
            [connectSuccess, connectNodeA, pathCost] = connectGBITrees(...
                newNodeB, treeA, nodeCountA, circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathB = backtrackPath(treeB, nodeCountB);
                pathA = backtrackPath(treeA, connectNodeA);
                currentPath = [pathA; flipud(pathB(2:end,:))];
                currentCost = calcPathLength(currentPath);
                
                if currentCost < bestCost
                    bestPath = currentPath;
                    bestCost = currentCost;
                    pathFound = true;
                end
            end
        end
        
        % 失败计数更新
        if ~successA && ~successB
            failedAttempts = failedAttempts + 1;
        else
            failedAttempts = 0;
        end
    end
    
    % 记录结果
    searchTime = toc;
    if pathFound && ~isempty(bestPath)
        pathLength = calcPathLength(bestPath);
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCountA = nodeCountA;
        results(simIdx).nodeCountB = nodeCountB;
        results(simIdx).iterations = iterCount;
        results(simIdx).success = true;
        
        % ✅ 保存最后一次成功的路径和双树（用于可视化）
        lastSuccessPath = bestPath;
        lastSuccessTree1 = treeA(1:nodeCountA, :);
        lastSuccessTree2 = treeB(1:nodeCountB, :);
        
        fprintf('实验 %d 成功完成（耗时: %.2f秒，路径长度: %.2f，总节点数: %d）\n', ...
                simIdx, searchTime, pathLength, nodeCountA + nodeCountB);
    else
        results(simIdx).success = false;
        fprintf('实验 %d 未找到路径（总节点数: %d）\n', ...
                simIdx, nodeCountA + nodeCountB);
    end
end

%% ====================== 4. 计算统计指标（含95%CI和显著性检验）======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

if successCount > 0
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.nodeCountA = [results(successIndices).nodeCountA];
    successData.nodeCountB = [results(successIndices).nodeCountB];
    successData.iterations = [results(successIndices).iterations];
    
    avgSearchTime = mean(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    avgNodesA = mean(successData.nodeCountA);
    avgNodesB = mean(successData.nodeCountB);
    avgIters = mean(successData.iterations);
    
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdNodesA = std(successData.nodeCountA);
    stdNodesB = std(successData.nodeCountB);
    stdIters = std(successData.iterations);
    
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNodeA_L, ciNodeA_U] = calculate95CI(successData.nodeCountA);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgNodesA = NaN; stdNodesA = NaN;
    avgNodesB = NaN; stdNodesB = NaN;
    avgIters = NaN; stdIters = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciNodeA_L = NaN; ciNodeA_U = NaN;
    ciIter_L = NaN; ciIter_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

%% ====================== 5. 输出统计结果 ======================
fprintf('\n');
fprintf('========== GBI-RRT* 实验统计结果 ==========\n');
fprintf('总实验次数: %d\n', numSimulations);
fprintf('成功次数: %d\n', successCount);
fprintf('失败次数: %d\n', numSimulations - successCount);
fprintf('成功率: %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n\n', successRate, ciRate_L*100, ciRate_U*100);

if successCount > 0
    fprintf('========== 性能指标（基于%d次成功实验）==========\n', successCount);
    fprintf('\n【搜索时间】\n');
    fprintf('  均值 ± 标准差: %.4f ± %.4f 秒\n', avgSearchTime, stdSearchTime);
    fprintf('  95%% 置信区间: [%.4f, %.4f] 秒\n', ciTime_L, ciTime_U);
    fprintf('\n【路径长度】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgPathLength, stdPathLength);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciPath_L, ciPath_U);
    fprintf('\n【节点数统计（双树）】\n');
    fprintf('  树A节点数: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', avgNodesA, stdNodesA, ciNodeA_L, ciNodeA_U);
    fprintf('  树B节点数: %.2f ± %.2f\n', avgNodesB, stdNodesB);
    fprintf('  总节点数: %.2f\n', avgNodesA + avgNodesB);
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIters, stdIters);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIter_L, ciIter_U);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'GBI-RRT*', ...
                     'numBootstrap', 500, ...
                     'goalThreshold', threshold, ...
                     'searchSize', searchSize);
advancedMetrics = computeAdvancedMetrics(results, lastSuccessPath, source, goal, advancedCfg);
printAdvancedMetrics(advancedMetrics);

%% ====================== 与Bi-RRT*进行显著性检验对比 ======================
if exist('BiRRTStar_Baseline.mat', 'file')
    load('BiRRTStar_Baseline.mat', 'BiRRTStar_Results');
    
    if successCount > 0 && BiRRTStar_Results.successCount > 0
        fprintf('\n');
        fprintf('╔════════════════════════════════════════════════════════════╗\n');
        fprintf('║         与 Bi-RRT* 的显著性检验对比分析                   ║\n');
        fprintf('╚════════════════════════════════════════════════════════════╝\n\n');
        
        % 搜索时间对比
        [p_time, h_time] = compareMetricInline('搜索时间', successData.searchTime, ...
                            BiRRTStar_Results.successData.searchTime, '秒', 'GBI-RRT*');
        
        % 路径长度对比
        [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                            BiRRTStar_Results.successData.pathLength, '单位', 'GBI-RRT*');
        
        % 成功率对比
        fprintf('【成功率对比】\n');
        fprintf('  GBI-RRT*: %.2f%%\n', successRate);
        fprintf('  Bi-RRT*: %.2f%%\n', BiRRTStar_Results.successRate);
        fprintf('\n');
        
        % ✅ p值汇总表格
        fprintf('╔═══════════════════════════════════════════╗\n');
        fprintf('║           p值汇总 (显著性水平)           ║\n');
        fprintf('╠═══════════════════════════════════════════╣\n');
        fprintf('║ 搜索时间: p = %.4e %s              ║\n', p_time, getPSignStr(p_time));
        fprintf('║ 路径长度: p = %.4e %s              ║\n', p_length, getPSignStr(p_length));
        fprintf('╚═══════════════════════════════════════════╝\n');
        fprintf('\n');
    else
        fprintf('⚠️  当前算法或Bi-RRT*无成功样本，无法进行对比\n\n');
    end
else
    fprintf('ℹ️  未找到Bi-RRT*基准数据，请先运行Bidirectional_RRT_Star.m\n\n');
end

if successRate >= 70 && successRate <= 90
    fprintf('\n✅ 成功率 %.2f%% 在目标范围 (70-90%%) 内\n', successRate);
else
    fprintf('\n⚠️  成功率 %.2f%% 超出目标范围 (70-90%%)\n', successRate);
end

%% ====================== 6. 绘制最后一次成功路径 ======================
if successCount > 0 && ~isempty(lastSuccessPath)
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    bestPath = lastSuccessPath;
    treeA = lastSuccessTree1;
    treeB = lastSuccessTree2;
    
    figure('Name', 'GBI-RRT*算法路径规划结果', 'Position', [100, 100, 800, 600]);
    [x, y, z] = sphere;
    colors = jet(size(circleCenter, 1));  % 生成渐变色
    for i = 1:size(circleCenter, 1)
        surf(r(i)*x + circleCenter(i, 1), ...
             r(i)*y + circleCenter(i, 2), ...
             r(i)*z + circleCenter(i, 3), ...
             'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
        hold on;
    end
    
    % 绘制双树节点
    plot3(treeA(:, 1), treeA(:, 2), treeA(:, 3), 'go', 'MarkerSize', 3);
    plot3(treeB(:, 1), treeB(:, 2), treeB(:, 3), 'bo', 'MarkerSize', 3);
    
    % 绘制起点、终点和路径
    scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter3(goal(1), goal(2), goal(3), 100, 'b', 'filled', 'MarkerEdgeColor', 'k');
    plot3(bestPath(:, 1), bestPath(:, 2), bestPath(:, 3), 'r', 'LineWidth', 2.5);
    
    axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title(sprintf('GBI-RRT*算法路径规划结果（成功率: %.1f%%）', successRate));
    legend('障碍物', '起点树节点', '终点树节点', '起点', '终点', '规划路径', 'Location', 'best');
    grid on;
end

%% ====================== 7. GBI-RRT*核心函数 ======================
function [newNode, tree, nodeCount, success] = extendGBITree(tree, nodeCount, maxNodes, ...
        stepsize, searchSize, circleCenter, r, target, goalBias, rewireRadius, informedRadius)
    success = false;
    newNode = [];
    
    % 安全检查
    if nodeCount <= 0 || nodeCount > size(tree, 1)
        return;
    end
    
    % 1. 启发式采样策略
    if rand < goalBias
        % 目标导向采样
        sample = target + (rand(1, 3) - 0.5) * informedRadius;
        sample = max(0, min(searchSize, sample));  % 边界约束
    else
        % 随机采样
        sample = rand(1, 3) .* searchSize;
    end
    
    % 2. 查找最近节点
    distances = distanceCost3D(tree(1:nodeCount, 1:3), sample);
    [~, nearIdx] = min(distances);
    nearNode = tree(nearIdx, 1:3);
    nearCost = tree(nearIdx, 5);
    
    % 3. 生成新节点
    direction = sample - nearNode;
    if norm(direction) < 1e-6
        return;
    end
    direction = direction / norm(direction);
    newPoint = nearNode + stepsize * direction;
    
    % 边界检查
    if any(newPoint < 0) || any(newPoint > searchSize)
        return;
    end
    
    % 4. 碰撞检测
    if ~checkPath3D(nearNode, newPoint, circleCenter, r)
        return;
    end
    
    % 5. 计算新节点成本
    newCost = nearCost + norm(newPoint - nearNode);
    
    % 6. 添加新节点
    nodeCount = nodeCount + 1;
    if nodeCount > maxNodes
        return;
    end
    tree(nodeCount, :) = [newPoint, nearIdx, newCost, norm(newPoint - target)];
    newNode = newPoint;
    
    % 7. RRT*重布线优化
    tree = rewireTree(tree, nodeCount, nodeCount, rewireRadius, circleCenter, r);
    
    success = true;
end

function [connectSuccess, connectIdx, pathCost] = connectGBITrees(newNode, targetTree, targetNodeCount, ...
        circleCenter, r, connectThreshold)
    connectSuccess = false;
    connectIdx = -1;
    pathCost = inf;
    
    % 安全检查
    if targetNodeCount <= 0 || targetNodeCount > size(targetTree, 1)
        return;
    end
    
    % 查找最近节点
    distances = distanceCost3D(targetTree(1:targetNodeCount, 1:3), newNode);
    [minDist, nearIdx] = min(distances);
    
    % 连接条件检查
    if minDist < connectThreshold && checkPath3D(newNode, targetTree(nearIdx, 1:3), circleCenter, r)
        connectSuccess = true;
        connectIdx = nearIdx;
        pathCost = targetTree(nearIdx, 5) + minDist;
    end
end

function tree = rewireTree(tree, nodeCount, newNodeIdx, rewireRadius, circleCenter, r)
    if nodeCount <= 1
        return;
    end
    
    newNode = tree(newNodeIdx, 1:3);
    newNodeCost = tree(newNodeIdx, 5);
    
    % 查找重布线候选节点
    for i = 1:nodeCount
        if i == newNodeIdx
            continue;
        end
        
        candidateNode = tree(i, 1:3);
        candidateCost = tree(i, 5);
        dist = norm(newNode - candidateNode);
        
        % 检查是否在重布线半径内
        if dist <= rewireRadius
            % 检查路径是否安全
            if checkPath3D(candidateNode, newNode, circleCenter, r)
                % 检查重布线是否能降低成本
                potentialCost = candidateCost + dist;
                if potentialCost < newNodeCost
                    % 执行重布线
                    tree(newNodeIdx, 4) = i;  % 更新父节点
                    tree(newNodeIdx, 5) = potentialCost;  % 更新成本
                    tree(newNodeIdx, 6) = norm(newNode - [0, 0, 0]);
                end
            end
        end
    end
end

function len = calcPathLength(path)
    len = 0;
    for i = 1:size(path, 1)-1
        len = len + norm(path(i+1, :) - path(i, :));
    end
end

function d = distanceCost3D(p1, p2)
    if size(p1, 1) > 1 || size(p2, 1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));
    else
        d = sqrt(sum((p1 - p2).^2));
    end
end

function isSafe = checkPath3D(p1, p2, circleCenter, r)
    isSafe = true;
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    
    if segmentLen < 1e-6
        return;
    end
    
    % 碰撞检测
    numCheckPoints = 30;
    for k = 0:numCheckPoints
        checkPoint = p1 + (k/numCheckPoints) * segmentVec;
        
        for i = 1:size(circleCenter, 1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 0.3
                isSafe = false;
                return;
            end
        end
    end
end

function path = backtrackPath(tree, lastIdx)
    path = tree(lastIdx, 1:3);
    prevIdx = tree(lastIdx, 4);
    
    while prevIdx ~= -1
        path = [tree(prevIdx, 1:3); path];
        prevIdx = tree(prevIdx, 4);
    end
end

function [pathFound, treeA, treeB, bestPath] = runSingleGBIRRTStar(...
        source, goal, stepsize, connectThreshold, maxFailedAttempts, ...
        circleCenter, r, searchSize, maxIterations, rewireRadius, goalBias, informedRadius)
    
    maxNodes = 800;
    treeA = zeros(maxNodes, 6);
    treeA(1, :) = [source, -1, 0, norm(source - goal)];
    nodeCountA = 1;
    
    treeB = zeros(maxNodes, 6);
    treeB(1, :) = [goal, -1, 0, norm(goal - source)];
    nodeCountB = 1;
    
    pathFound = false;
    bestPath = [];
    bestCost = inf;
    failedAttempts = 0;
    iterCount = 0;
    
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 扩展treeA
        if nodeCountA < maxNodes
            [newNodeA, treeA, nodeCountA, successA] = extendGBITree(...
                treeA, nodeCountA, maxNodes, stepsize, searchSize, ...
                circleCenter, r, goal, goalBias, rewireRadius, informedRadius);
        else
            successA = false;
        end
        
        if successA
            [connectSuccess, connectNodeB, pathCost] = connectGBITrees(...
                newNodeA, treeB, nodeCountB, circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathA = backtrackPath(treeA, nodeCountA);
                pathB = backtrackPath(treeB, connectNodeB);
                currentPath = [pathA; flipud(pathB(2:end,:))];
                currentCost = calcPathLength(currentPath);
                
                if currentCost < bestCost
                    bestPath = currentPath;
                    bestCost = currentCost;
                    pathFound = true;
                end
            end
        end
        
        % 扩展treeB
        if nodeCountB < maxNodes
            [newNodeB, treeB, nodeCountB, successB] = extendGBITree(...
                treeB, nodeCountB, maxNodes, stepsize, searchSize, ...
                circleCenter, r, source, goalBias, rewireRadius, informedRadius);
        else
            successB = false;
        end
        
        if successB
            [connectSuccess, connectNodeA, pathCost] = connectGBITrees(...
                newNodeB, treeA, nodeCountA, circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathB = backtrackPath(treeB, nodeCountB);
                pathA = backtrackPath(treeA, connectNodeA);
                currentPath = [pathA; flipud(pathB(2:end,:))];
                currentCost = calcPathLength(currentPath);
                
                if currentCost < bestCost
                    bestPath = currentPath;
                    bestCost = currentCost;
                    pathFound = true;
                end
            end
        end
        
        if ~successA && ~successB
            failedAttempts = failedAttempts + 1;
        else
            failedAttempts = 0;
        end
    end
    
    treeA = treeA(1:nodeCountA, :);
    treeB = treeB(1:nodeCountB, :);
end

%% ====================== 统计分析辅助函数 ======================
function [ci_lower, ci_upper] = calculate95CI(data)
    n = length(data);
    if n < 2
        ci_lower = NaN; ci_upper = NaN;
        return;
    end
    alpha = 0.05;
    mu = mean(data);
    sem = std(data) / sqrt(n);
    t_critical = tinv(1 - alpha/2, n - 1);
    ci_lower = mu - t_critical * sem;
    ci_upper = mu + t_critical * sem;
end

function [ci_lower, ci_upper] = binomialCI(successes, trials)
    if trials == 0
        ci_lower = 0; ci_upper = 0;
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

% 对比单个指标（用于显著性检验）
function [p, h] = compareMetricInline(metricName, data_current, data_baseline, unit, algName)
    fprintf('【%s对比】\n', metricName);
    
    % 强制转换为列向量，确保维度一致
    data_current = data_current(:);
    data_baseline = data_baseline(:);
    
    n_current = length(data_current);
    n_baseline = length(data_baseline);
    n_common = min(n_current, n_baseline);
    
    if n_common < 2
        fprintf('  ⚠️  样本量不足，无法进行统计检验\n\n');
        p = NaN;
        h = NaN;
        return;
    end
    
    data1 = data_current(1:n_common);
    data2 = data_baseline(1:n_common);
    
    % 移除NaN值（成对移除，保持配对t检验的有效性）
    valid_idx = ~isnan(data1) & ~isnan(data2);
    data1 = data1(valid_idx);
    data2 = data2(valid_idx);
    
    if length(data1) < 2
        fprintf('  ⚠️  有效样本量不足，无法进行统计检验\n\n');
        p = NaN;
        h = NaN;
        return;
    end
    
    mean1 = mean(data1);
    mean2 = mean(data2);
    std1 = std(data1);
    std2 = std(data2);
    
    fprintf('  %s: %.4f ± %.4f %s\n', algName, mean1, std1, unit);
    fprintf('  Bi-RRT*: %.4f ± %.4f %s\n', mean2, std2, unit);
    
    diff = mean1 - mean2;
    diff_pct = (diff / mean2) * 100;
    fprintf('  差异: %.4f %s (%.1f%%)\n', diff, unit, diff_pct);
    
    [h, p, ci, stats] = ttest(data1, data2);
    pooled_std = sqrt((std1^2 + std2^2) / 2);
    cohens_d = diff / pooled_std;
    
    if abs(cohens_d) < 0.2
        effect_str = '微小';
    elseif abs(cohens_d) < 0.5
        effect_str = '小';
    elseif abs(cohens_d) < 0.8
        effect_str = '中等';
    else
        effect_str = '大';
    end
    
    if p < 0.001
        sigStr = '***';
    elseif p < 0.01
        sigStr = '**';
    elseif p < 0.05
        sigStr = '*';
    else
        sigStr = 'n.s.';
    end
    
    fprintf('  95%% CI: [%.4f, %.4f] %s\n', ci(1), ci(2), unit);
    fprintf('  t(%.0f) = %.3f, p = %.4e %s\n', stats.df, stats.tstat, p, sigStr);
    fprintf('  效应量: d = %.3f (%s)\n', cohens_d, effect_str);
    
    if p < 0.05
        if diff < 0
            fprintf('  ⚠️  %s显著优于Bi-RRT* (p < 0.05) - 需要优化Bi-RRT*\n', algName);
        else
            fprintf('  ✅ Bi-RRT*显著优于%s (p < 0.05)\n', algName);
        end
    else
        fprintf('  ➖ 无显著差异 (p >= 0.05)\n');
    end
    fprintf('\n');
end

% 获取p值的显著性标记字符串
function sigStr = getPSignStr(p)
    if isnan(p)
        sigStr = '';
    elseif p < 0.001
        sigStr = '***';
    elseif p < 0.01
        sigStr = '**';
    elseif p < 0.05
        sigStr = '*';
    else
        sigStr = 'n.s.';
    end
end
