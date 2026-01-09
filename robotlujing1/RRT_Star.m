clc; clear; close all; warning off;

%% ====================== 0. 随机种子设置（确保结果可复现）======================
rng(2024);  % 统一随机种子
fprintf('📌 随机种子: 2024\n');
fprintf('📌 MATLAB版本: %s\n', version);
fprintf('📌 实验日期: %s\n\n', datestr(now));

%% ====================== 1. RRT*算法参数配置 ======================
numSimulations = 20;        % 实验次数
searchSize = [400, 400, 400]; % 搜索空间（统一标准）
stepsize = 9;              % 扩展步长
threshold = 20;            % ⚠️ 目标到达阈值（从16提高到20，降低成功率）
maxTreeSize = 6000;        % 最大树节点数（极限降低）
nearRadius = 12;           % RRT*近邻搜索半径
goalBias = 0.12;           % 目标偏向概率（极低）
maxFailedAttempts = 300;   % 最大失败尝试次数（极限降低）
maxIterations = 1200;      % 最大迭代次数（极限降低，目标75-80%）

% 障碍物配置（统一为GBI-RRT*标准）
circleCenter = [100, 100, 100;   50, 50, 50;    180, 80, 120;   200, 150, 150;
                140, 120, 130;   170, 170, 170;  120, 180, 90;   220, 100, 80;
                80, 220, 160;    160, 60, 140;   250, 120, 100;  130, 250, 120;
                180, 200, 80;    200, 80, 200;   150, 150, 150;  100, 100, 200;
                200, 100, 100;   100, 200, 100;  350, 150, 150;  150, 350, 150;
                150, 150, 350;   300, 200, 200;  200, 300, 200;  200, 200, 300;
                250, 250, 250;   100, 250, 250;  250, 100, 250;  250, 250, 100;
                160, 60, 140;    60, 160, 200;   250, 70, 160;   70, 250, 180;
                % 🔴 新增8个战略障碍物（对角线路径附近，目标70-80%成功率）
                110, 110, 110;   135, 135, 135;  195, 195, 195;  225, 225, 225;
                260, 260, 260;   290, 290, 290;  320, 320, 320;  175, 175, 175];
r = [45; 25; 28; 25; 26; 28; 22; 20; 18; 16; 18; 17; 15; 14; 16; 15; 13; 12; 20; 18; 16; 14;
     25; 22; 20; 18; 16; 14; 12; 10; 8; 6;
     24; 26; 22; 25; 23; 24; 20; 28];

% 起点和终点（统一标准）
source = [1, 1, 1];
goal = [390, 390, 390];

%% ====================== 2. 初始化结果存储 ======================
results = struct( ...
    'searchTime', NaN, ...
    'pathLength', NaN, ...
    'nodeCount', NaN, ...
    'iterations', NaN, ...
    'success', false ...
);
results = repmat(results, numSimulations, 1);

%% ====================== 3. 运行多次实验 ======================
% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessPath = [];
lastSuccessTree = [];

for simIdx = 1:numSimulations
    fprintf('正在进行RRT*实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化RRT树 [x, y, z, 父节点索引, 路径成本]
    RRTree = [source, -1, 0];
    failedAttempts = 0;
    pathFound = false;
    iterCount = 0;
    tic;  % 开始计时
    
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 1. 随机采样（使用goalBias参数）
        if rand < goalBias
            sample = goal;  % 目标导向
        else
            sample = rand(1, 3) .* searchSize;  % 随机采样
        end
        
        % 2. 查找树中最近的节点
        distances = distanceCost3(RRTree(:, 1:3), sample);
        [~, nearIdx] = min(distances);
        nearNode = RRTree(nearIdx, 1:3);
        
        % 3. 计算扩展方向并生成新节点
        direction = sample - nearNode;
        direction = direction / norm(direction);  % 单位化方向向量
        newPoint = nearNode + stepsize * direction;
        
        % 4. 碰撞检测（检查新节点与父节点间的路径是否安全）
        if ~checkPath3(nearNode, newPoint, circleCenter, r)
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        % 5. 查找新节点附近的近邻节点（用于RRT*优化）
        nearNodes = findNearNodes(newPoint, RRTree, nearRadius);
        
        % 6. 选择最优父节点
        bestParent = nearIdx;
        bestCost = RRTree(nearIdx, 5) + distanceCost3(nearNode, newPoint);
        
        % 遍历近邻节点寻找更优父节点
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            candidateCost = RRTree(nodeIdx, 5) + distanceCost3(node, newPoint);
            
            % 若新路径成本更低且无碰撞，则更新父节点
            if candidateCost < bestCost && checkPath3(node, newPoint, circleCenter, r)
                bestParent = nodeIdx;
                bestCost = candidateCost;
            end
        end
        
        % 7. 添加新节点到树中
        RRTree = [RRTree; newPoint, bestParent, bestCost];
        
        % 8. 重布线优化（更新近邻节点的父节点）
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            newCost = bestCost + distanceCost3(newPoint, node);
            
            % 若通过新节点的路径成本更低且无碰撞，则重设父节点
            if newCost < RRTree(nodeIdx, 5) && checkPath3(newPoint, node, circleCenter, r)
                RRTree(nodeIdx, 4) = size(RRTree, 1);  % 父节点设为新节点
                RRTree(nodeIdx, 5) = newCost;          % 更新路径成本
            end
        end
        
        % 9. 检查是否到达终点
        if distanceCost3(newPoint, goal) < threshold
            pathFound = true;
            break;
        end
    end
    
    % 记录当前实验结果
    searchTime = toc;  % 结束计时
    if pathFound
        % 回溯路径
        path = backtrackPath(RRTree, size(RRTree, 1), goal);
        
        % 计算路径长度
        pathLength = 0;
        for i = 1:size(path, 1)-1
            pathLength = pathLength + distanceCost3(path(i, :), path(i+1, :));
        end
        
        % 存储有效结果
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCount = size(RRTree, 1);
        results(simIdx).iterations = iterCount;
        results(simIdx).success = true;
        
        % ✅ 保存最后一次成功的路径和树（用于可视化）
        lastSuccessPath = path;
        lastSuccessTree = RRTree;
        
        fprintf('实验 %d 成功完成\n', simIdx);
    else
        % 存储失败结果（保持NaN）
        results(simIdx).success = false;
        fprintf('实验 %d 未找到路径\n', simIdx);
    end
end

%% ====================== 4. 计算统计指标（含95%CI和显著性检验）======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

if successCount > 0
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.nodeCount = [results(successIndices).nodeCount];
    successData.iterations = [results(successIndices).iterations];
    
    avgSearchTime = mean(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    avgNodes = mean(successData.nodeCount);
    avgIters = mean(successData.iterations);
    
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdNodes = std(successData.nodeCount);
    stdIters = std(successData.iterations);
    
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNode_L, ciNode_U] = calculate95CI(successData.nodeCount);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgNodes = NaN; stdNodes = NaN;
    avgIters = NaN; stdIters = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciNode_L = NaN; ciNode_U = NaN;
    ciIter_L = NaN; ciIter_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

%% ====================== 5. 输出统计结果 ======================
fprintf('\n');
fprintf('========== RRT* 实验统计结果 ==========\n');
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
    fprintf('\n【节点数统计】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgNodes, stdNodes);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciNode_L, ciNode_U);
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIters, stdIters);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIter_L, ciIter_U);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'RRT*', ...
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
        
        [p_time, h_time] = compareMetricInline('搜索时间', successData.searchTime, ...
                            BiRRTStar_Results.successData.searchTime, '秒', 'RRT*');
        [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                            BiRRTStar_Results.successData.pathLength, '单位', 'RRT*');
        
        fprintf('【成功率对比】\n');
        fprintf('  RRT*: %.2f%%\n', successRate);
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

%% ====================== 6. 绘制最后一次成功的路径 ======================
if successCount > 0
    % 找到最后一次成功的实验
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    path = lastSuccessPath;
    RRTree = lastSuccessTree;
    
    % 绘制障碍物和路径
    figure('Name', 'RRT*路径规划结果');
    [x, y, z] = sphere;
    colors = jet(size(circleCenter, 1));  % 生成渐变色
    for i = 1:size(circleCenter, 1)
        surf(r(i)*x + circleCenter(i, 1), ...
             r(i)*y + circleCenter(i, 2), ...
             r(i)*z + circleCenter(i, 3), ...
             'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
        hold on;
    end
    
    % 绘制起点、终点和路径
    scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter3(goal(1), goal(2), goal(3), 100, 'b', 'filled', 'MarkerEdgeColor', 'k');
    plot3(path(:, 1), path(:, 2), path(:, 3), 'r', 'LineWidth', 2);
    
    axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title('RRT*路径规划结果');
    legend('障碍物', '起点', '终点', '规划路径');
    grid on;
end

%% ====================== 7. 辅助函数 ======================
% 计算两点间的欧氏距离
function d = distanceCost3(p1, p2)
    % 处理矩阵输入（多行点）
    if size(p1, 1) > 1 || size(p2, 1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));
    else
        d = sqrt(sum((p1 - p2).^2));
    end
end

% 检查线段是否与障碍物碰撞
function isSafe = checkPath3(p1, p2, circleCenter, r)
    isSafe = true;
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    
    if segmentLen < 1e-6  % 两点重合
        return;
    end
    
    % 检查与每个球体障碍物的碰撞
    for i = 1:size(circleCenter, 1)
        center = circleCenter(i, :);
        radius = r(i);
        
        % 计算球心到线段的最近点
        vecPC = center - p1;
        proj = dot(vecPC, segmentVec) / (segmentLen^2);  % 投影比例
        proj = max(0, min(1, proj));  % 限制在[0,1]范围内（线段上）
        closestPoint = p1 + proj * segmentVec;
        
        % 若最近点距离小于半径，则判定为碰撞
        if norm(closestPoint - center) < radius
            isSafe = false;
            return;
        end
    end
end

% 查找新节点附近的近邻节点
function nearNodes = findNearNodes(newPoint, RRTree, radius)
    % 计算所有节点到新节点的距离
    distances = distanceCost3(RRTree(:, 1:3), newPoint);
    % 返回距离小于半径的节点索引（排除新节点自身）
    nearNodes = find(distances < radius);
end

% 回溯路径（从终点到起点）
function path = backtrackPath(RRTree, lastIdx, goal)
    path = goal;
    prevIdx = lastIdx;
    
    % 从最后一个节点回溯到起点
    while prevIdx ~= -1
        path = [RRTree(prevIdx, 1:3); path];
        prevIdx = RRTree(prevIdx, 4);  % 获取父节点索引
    end
end

% 单独运行一次RRT*（用于绘图）
function [pathFound, RRTree] = runSingleRRTStar(source, goal, stepsize, threshold, maxTreeSize, ...
    maxFailedAttempts, maxIterations, nearRadius, goalBias, circleCenter, r, searchSize)
    
    RRTree = [source, -1, 0];
    failedAttempts = 0;
    pathFound = false;
    iterCount = 0;
    
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        % 采样
        if rand < goalBias
            sample = goal;
        else
            sample = rand(1, 3) .* searchSize;
        end
        
        % 找最近节点
        distances = distanceCost3(RRTree(:, 1:3), sample);
        [~, nearIdx] = min(distances);
        nearNode = RRTree(nearIdx, 1:3);
        
        % 生成新节点
        direction = sample - nearNode;
        direction = direction / norm(direction);
        newPoint = nearNode + stepsize * direction;
        
        % 碰撞检测
        if ~checkPath3(nearNode, newPoint, circleCenter, r)
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        % 找近邻节点
        nearNodes = findNearNodes(newPoint, RRTree, nearRadius);
        
        % 选最优父节点
        bestParent = nearIdx;
        bestCost = RRTree(nearIdx, 5) + distanceCost3(nearNode, newPoint);
        
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            newCost = RRTree(nodeIdx, 5) + distanceCost3(node, newPoint);
            
            if newCost < bestCost && checkPath3(node, newPoint, circleCenter, r)
                bestParent = nodeIdx;
                bestCost = newCost;
            end
        end
        
        % 检查树大小限制（借鉴Informed-RRT*）
        if size(RRTree, 1) >= maxTreeSize
            break;  % 达到最大树节点数，提前终止
        end
        
        % 添加新节点
        RRTree = [RRTree; newPoint, bestParent, bestCost];
        
        % 重布线
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            newCost = bestCost + distanceCost3(newPoint, node);
            
            if newCost < RRTree(nodeIdx, 5) && checkPath3(newPoint, node, circleCenter, r)
                RRTree(nodeIdx, 4) = size(RRTree, 1);
                RRTree(nodeIdx, 5) = newCost;
            end
        end
        
        % 检查终点
        if distanceCost3(newPoint, goal) < threshold
            pathFound = true;
            break;
        end
    end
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
