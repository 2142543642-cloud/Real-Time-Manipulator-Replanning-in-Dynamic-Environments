clc; clear; close all; warning off;

%% ====================== 1. 实验配置（统一参数） ======================
numSimulations = 20;  % 实验次数（统一为20次）
rng(42);  % 固定随机种子，保证可重复性

% 初始化结果存储
results = struct(...
    'searchTime', NaN, ...
    'pathLength', NaN, ...
    'nodeCount', NaN, ...
    'iterations', NaN, ...
    'success', false);
results = repmat(results,  numSimulations, 1);

%% ====================== 2. 统一环境配置 ======================
% 搜索空间（统一配置）
searchSize = [350, 350, 350];

% 起点和终点（统一配置）
source = [1, 1, 1];
goal = [390, 390, 390];

% 障碍物配置（增强版：32+8个战略障碍物，增加难度 → 目标70-80%成功率）
% 🔴 新增障碍物在对角线关键路径上，阻挡从(1,1,1)到(390,390,390)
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
                260, 260, 260;   290, 290, 290;  320, 320, 320;  175, 175, 175];
r = [45; 25; 28; 25; 26; 28; 22; 20; 18; 16; 18; 17; 15; 14; 16; 15; 13; 12; 20; 18; 16; 14;
     25; 22; 20; 18; 16; 14; 12; 10; 8; 6;
     % 新增障碍物半径（稍大一些，增加阻挡效果）
     24; 26; 22; 25; 23; 24; 20; 28];

%% ====================== 3. 算法参数（Basic RRT） ======================
% ✅ 新策略：增加障碍物难度 + 恢复合理参数
% 🔴 40个障碍物（32原有+8对角线战略） → 环境更难
stepsize = 9;               % 步长
threshold = 16;             % ✅ 恢复到16（环境已经更难了）
maxIterations = 2000;       % ✅ 恢复合理值（给足够时间应对新障碍物）
maxTreeSize = 3000;         % ✅ 恢复合理值（需要更多探索）
goalBias = 0.20;            % ✅ 恢复合理值（保持效率）
maxFailedAttempts = 500;    % ✅ 恢复合理值（给足够容忍）

%% ====================== 4. 运行多次实验 ======================
% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessPath = [];
lastSuccessTree = [];

for simIdx = 1:numSimulations
    fprintf('正在进行实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化
    RRTree = double([source, -1]);  % [x,y,z, parent]
    iterCount = 0;
    pathFound = false;
    
    tic;  % 开始计时
    
    % RRT主循环
    while iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 随机采样（目标偏向）
        if rand < goalBias
            sample = goal;
        else
            sample = rand(1, 3) .* searchSize;
        end
        
        % 找最近节点
        distances = distanceCost3(RRTree(:, 1:3), sample);
        [~, nearestIdx] = min(distances);
        closestNode = RRTree(nearestIdx, 1:3);
        
        % 计算新节点
        direction = sample - closestNode;
        dist = norm(direction);
        
        if dist < 1e-6  % 避免零向量
            continue;
        end
        
        direction = direction / dist;  % 单位化
        
        if dist < stepsize
            newPoint = sample;
        else
            newPoint = closestNode + stepsize * direction;
        end
        
        % 碰撞检测
        if isCollision(closestNode, newPoint, circleCenter, r)
            continue;
        end
        
        % 检查是否到达终点
        if distanceCost3(newPoint, goal) < threshold
            RRTree = [RRTree; newPoint, nearestIdx];
            pathFound = true;
            break;
        end
        
        % 检查节点是否过密
        if min(distanceCost3(RRTree(:, 1:3), newPoint)) < threshold * 0.5
            continue;
        end
        
        % 添加新节点到树中
        RRTree = [RRTree; newPoint, nearestIdx];
        
        % ⚠️ 检查树规模限制（硬限制，添加节点后立即检查）
        if size(RRTree, 1) >= maxTreeSize
            fprintf('⚠️ 实验 %d：达到最大树节点数限制 (%d)，强制终止\n', simIdx, maxTreeSize);
            break;
        end
    end
    
    % 记录实验结果
    searchTime = toc;
    
    if pathFound
        % 回溯路径
        path = goal;
        currentIdx = size(RRTree, 1);
        
        while currentIdx > 0
            path = [RRTree(currentIdx, 1:3); path];
            currentIdx = RRTree(currentIdx, 4);
        end
        
        % 计算路径长度
        pathLength = 0;
        for i = 1:size(path, 1) - 1
            pathLength = pathLength + distanceCost3(path(i, :), path(i+1, :));
        end
        
        % 存储成功结果
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCount = size(RRTree, 1);
        results(simIdx).iterations = iterCount;
        results(simIdx).success = true;
        
        % ✅ 保存最后一次成功的路径和树（用于可视化）
        lastSuccessPath = path;
        lastSuccessTree = RRTree;
        
        fprintf('实验 %d 成功完成 (%.4f秒, 路径长度: %.2f)\n', ...
                simIdx, searchTime, pathLength);
    else
        results(simIdx).success = false;
        fprintf('实验 %d 未找到路径\n', simIdx);
    end
end

%% ====================== 5. 统计分析 ======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

fprintf('\n========== Basic RRT 实验统计结果 ==========\n');
fprintf('总实验次数: %d\n', numSimulations);
fprintf('成功次数: %d\n', successCount);
fprintf('失败次数: %d\n', numSimulations - successCount);

% 提取成功实验的数据
if successCount > 0
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.nodeCount = [results(successIndices).nodeCount];
    successData.iterations = [results(successIndices).iterations];
    
    % 计算均值和标准差
    avgSearchTime = mean(successData.searchTime);
    stdSearchTime = std(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    stdPathLength = std(successData.pathLength);
    avgNodeCount = mean(successData.nodeCount);
    stdNodeCount = std(successData.nodeCount);
    avgIterations = mean(successData.iterations);
    stdIterations = std(successData.iterations);
    
    % === 计算95%置信区间 ===
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNode_L, ciNode_U] = calculate95CI(successData.nodeCount);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
    
    % === 计算成功率的95%CI（二项分布）===
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgNodeCount = NaN; stdNodeCount = NaN;
    avgIterations = NaN; stdIterations = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciNode_L = NaN; ciNode_U = NaN;
    ciIter_L = NaN; ciIter_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

% 输出统计结果
fprintf('\n【成功率】\n');
fprintf('  成功率: %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n', ...
        successRate, ciRate_L * 100, ciRate_U * 100);

if successCount > 0
    fprintf('\n【搜索时间】\n');
    fprintf('  均值 ± 标准差: %.4f ± %.4f 秒\n', avgSearchTime, stdSearchTime);
    fprintf('  95%% 置信区间: [%.4f, %.4f] 秒\n', ciTime_L, ciTime_U);
    
    fprintf('\n【路径长度】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgPathLength, stdPathLength);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciPath_L, ciPath_U);
    
    fprintf('\n【节点数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 个\n', avgNodeCount, stdNodeCount);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 个\n', ciNode_L, ciNode_U);
    
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 次\n', avgIterations, stdIterations);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 次\n', ciIter_L, ciIter_U);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'Basic RRT', ...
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
                        BiRRTStar_Results.successData.searchTime, '秒', 'Basic RRT');
    
    % 路径长度对比
    [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                        BiRRTStar_Results.successData.pathLength, '单位', 'Basic RRT');
    
    % 成功率对比
    fprintf('【成功率对比】\n');
    fprintf('  Basic RRT: %.2f%%\n', successRate);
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
if successCount > 0 && ~isempty(lastSuccessPath)
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    finalPath = lastSuccessPath;
    finalTree = lastSuccessTree;
    
    if ~isempty(finalPath)
        figure('Name', 'Basic RRT路径规划结果', 'Position', [100, 100, 800, 600]);
        [x, y, z] = sphere;
        
        % 绘制球体障碍物
        for i = 1:size(circleCenter, 1)
            surf(r(i)*x + circleCenter(i, 1), ...
                 r(i)*y + circleCenter(i, 2), ...
                 r(i)*z + circleCenter(i, 3), ...
                 'FaceColor', [0.8 0.8 0.8], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
            hold on;
        end
        
        % 绘制搜索树（淡蓝色）
        for i = 2:size(finalTree, 1)
            parentIdx = finalTree(i, 4);
            plot3([finalTree(parentIdx, 1), finalTree(i, 1)], ...
                  [finalTree(parentIdx, 2), finalTree(i, 2)], ...
                  [finalTree(parentIdx, 3), finalTree(i, 3)], ...
                  'c-', 'LineWidth', 0.5);
        end
        
        % 绘制起点和终点
        scatter3(source(1), source(2), source(3), 100, 'g', 'filled', ...
                'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
        scatter3(goal(1), goal(2), goal(3), 100, 'r', 'filled', ...
                'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
        
        % 绘制最优路径
        plot3(finalPath(:, 1), finalPath(:, 2), finalPath(:, 3), ...
              'r-', 'LineWidth', 2.5);
        
        % 图形设置
        axis equal;
        xlabel('X', 'FontSize', 12);
        ylabel('Y', 'FontSize', 12);
        zlabel('Z', 'FontSize', 12);
        title(sprintf('Basic RRT路径规划结果 (成功率: %.1f%%)', successRate), ...
              'FontSize', 14);
        legend('障碍物', '搜索树', '起点', '终点', '规划路径', 'Location', 'best');
        grid on;
        view(45, 30);
        
        % 添加统计信息文本框
        dim = [0.15 0.7 0.3 0.2];
        str = {sprintf('成功率: %.1f%%', successRate), ...
               sprintf('平均时间: %.3f秒', avgSearchTime), ...
               sprintf('平均长度: %.1f', avgPathLength), ...
               sprintf('平均节点: %.0f', avgNodeCount)};
        annotation('textbox', dim, 'String', str, 'FitBoxToText', 'on', ...
                   'BackgroundColor', 'white', 'EdgeColor', 'black');
        
        % 强制显示图形
        drawnow;
        fprintf('\n✅ 可视化图形已生成！请查看图形窗口。\n');
    end
else
    fprintf('\n⚠️  无成功实验，无法生成可视化图形\n');
end

%% ====================== 辅助函数 ======================

% 计算三维欧氏距离
function d = distanceCost3(p1, p2)
    if size(p1, 1) > 1 || size(p2, 1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));
    else
        d = sqrt(sum((p1 - p2).^2));
    end
end

% 碰撞检测（球体障碍物）
function collision = isCollision(p1, p2, circleCenter, r)
    collision = false;
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    
    if segmentLen < 1e-6
        return;
    end
    
    % 密集采样检测
    numCheckPoints = 20;
    for k = 0:numCheckPoints
        checkPoint = p1 + (k / numCheckPoints) * segmentVec;
        
        for i = 1:size(circleCenter, 1)
            center = circleCenter(i, :);
            radius = r(i);
            
            if norm(checkPoint - center) < radius - 0.3
                collision = true;
                return;
            end
        end
    end
end

% 单独运行一次RRT（用于绘图）
function [path, RRTree] = runSingleRRT(source, goal, stepsize, threshold, maxTreeSize, ...
    maxIterations, searchSize, circleCenter, r, goalBias)
    
    RRTree = double([source, -1]);
    iterCount = 0;
    pathFound = false;
    
    while iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 随机采样
        if rand < goalBias
            sample = goal;
        else
            sample = rand(1, 3) .* searchSize;
        end
        
        % 找最近节点
        distances = distanceCost3(RRTree(:, 1:3), sample);
        [~, nearestIdx] = min(distances);
        closestNode = RRTree(nearestIdx, 1:3);
        
        % 生成新节点
        direction = sample - closestNode;
        dist = norm(direction);
        
        if dist < 1e-6
            continue;
        end
        
        direction = direction / dist;
        
        if dist < stepsize
            newPoint = sample;
        else
            newPoint = closestNode + stepsize * direction;
        end
        
        % 碰撞检测
        if isCollision(closestNode, newPoint, circleCenter, r)
            continue;
        end
        
        % 检查终点
        if distanceCost3(newPoint, goal) < threshold
            RRTree = [RRTree; newPoint, nearestIdx];
            pathFound = true;
            break;
        end
        
        % 检查节点过密
        if min(distanceCost3(RRTree(:, 1:3), newPoint)) < threshold * 0.5
            continue;
        end
        
        % 检查树大小限制
        if size(RRTree, 1) >= maxTreeSize
            break;
        end
        
        % 添加新节点
        RRTree = [RRTree; newPoint, nearestIdx];
    end
    
    % 回溯路径
    if pathFound
        path = goal;
        currentIdx = size(RRTree, 1);
        
        while currentIdx > 0
            path = [RRTree(currentIdx, 1:3); path];
            currentIdx = RRTree(currentIdx, 4);
        end
    else
        path = [];
    end
end

% 计算95%置信区间
function [ci_lower, ci_upper] = calculate95CI(data)
    n = length(data);
    if n < 2
        ci_lower = NaN;
        ci_upper = NaN;
        return;
    end
    
    mu = mean(data);
    sigma = std(data);
    se = sigma / sqrt(n);
    
    % t分布临界值（双侧，alpha=0.05）
    t_critical = tinv(0.975, n - 1);
    
    ci_lower = mu - t_critical * se;
    ci_upper = mu + t_critical * se;
end

% 二项分布95%置信区间（Wilson score interval）
function [ci_lower, ci_upper] = binomialCI(successes, total)
    if total == 0
        ci_lower = 0;
        ci_upper = 0;
        return;
    end
    
    p = successes / total;
    z = 1.96;  % 95%置信水平
    
    denominator = 1 + z^2 / total;
    center = (p + z^2 / (2 * total)) / denominator;
    margin = z * sqrt(p * (1 - p) / total + z^2 / (4 * total^2)) / denominator;
    
    ci_lower = max(0, center - margin);
    ci_upper = min(1, center + margin);
end

% 对比单个指标（用于显著性检验）
function [p, h] = compareMetricInline(metricName, data_current, data_baseline, unit, algName)
    fprintf('【%s对比】\n', metricName);
    
    % 强制转换为列向量，确保维度一致
    data_current = data_current(:);
    data_baseline = data_baseline(:);
    
    % 数据对齐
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
    
    % 基本统计量
    mean1 = mean(data1);
    mean2 = mean(data2);
    std1 = std(data1);
    std2 = std(data2);
    
    fprintf('  %s: %.4f ± %.4f %s\n', algName, mean1, std1, unit);
    fprintf('  Bi-RRT*: %.4f ± %.4f %s\n', mean2, std2, unit);
    
    % 差异
    diff = mean1 - mean2;
    diff_pct = (diff / mean2) * 100;
    fprintf('  差异: %.4f %s (%.1f%%)\n', diff, unit, diff_pct);
    
    % 配对t检验
    [h, p, ci, stats] = ttest(data1, data2);
    
    % 效应量 (Cohen's d)
    pooled_std = sqrt((std1^2 + std2^2) / 2);
    cohens_d = diff / pooled_std;
    
    % 效应量解释
    if abs(cohens_d) < 0.2
        effect_str = '微小';
    elseif abs(cohens_d) < 0.5
        effect_str = '小';
    elseif abs(cohens_d) < 0.8
        effect_str = '中等';
    else
        effect_str = '大';
    end
    
    % 显著性标记
    if p < 0.001
        sigStr = '***';
    elseif p < 0.01
        sigStr = '**';
    elseif p < 0.05
        sigStr = '*';
    else
        sigStr = 'n.s.';
    end
    
    % 输出统计结果
    fprintf('  95%% CI: [%.4f, %.4f] %s\n', ci(1), ci(2), unit);
    fprintf('  t(%.0f) = %.3f, p = %.4e %s\n', stats.df, stats.tstat, p, sigStr);
    fprintf('  效应量: d = %.3f (%s)\n', cohens_d, effect_str);
    
    % 结论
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

% 获取p值显著性标记字符串
function sigStr = getPSignStr(p)
    if isnan(p)
        sigStr = 'N/A  ';
    elseif p < 0.001
        sigStr = '***  ';
    elseif p < 0.01
        sigStr = '**   ';
    elseif p < 0.05
        sigStr = '*    ';
    else
        sigStr = 'n.s. ';
    end
end
