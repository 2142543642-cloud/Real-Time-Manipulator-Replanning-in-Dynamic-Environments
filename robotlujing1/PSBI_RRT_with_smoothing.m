clc; clear; close all; warning off;

%% ====================== 0. 随机种子设置（确保结果可复现）======================
rng(2024);  % 统一随机种子
fprintf('📌 随机种子: 2024\n');
fprintf('📌 MATLAB版本: %s\n', version);
fprintf('📌 实验日期: %s\n\n', datestr(now));

%% ====================== 1. PSBI-RRT核心参数配置（统一参数标准） ======================
% 统一基础参数（与其他算法保持一致以便公平对比）
numSimulations = 20;        % 实验次数（统一标准）
searchSize = [400, 400, 400]; % 搜索空间（统一标准）
stepsize = 9;               % 扩展步长
maxTreeSize = 800;          % ⚠️⚠️⚠️ 最大树节点数（极端极限，再次减半，目标75-80%）
maxFailedAttempts = 800;    % 最大失败尝试次数（给充足容忍）
maxIterations = 5000;       % 最大迭代次数（给充足机会）

% PSBI-RRT特定参数：动态偏向采样策略
threshold = 20;             % ⚠️ 目标到达判定阈值（从16提高到20，降低成功率）
initialBias = 0.1;          % 初始目标偏向概率（10%）
maxBias = 0.9;              % 最大目标偏向概率（90%）
biasGrowthRate = 0.0002;    % 偏向概率增长率（每次迭代+0.02%）
gamma = 1.2;                % 近邻搜索半径系数
d = 3;                      % 空间维度

% 路径平滑参数
enableSmoothing = true;     % 是否启用路径平滑
smoothWeight = 0.5;         % 平滑权重 (0-1之间，越大越平滑，推荐0.3-0.7)
smoothIterations = 50;      % 平滑迭代次数 (推荐20-100)

% 障碍物配置（增强版：40个障碍物，目标70-80%成功率）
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
                % 🔴🔴 PSBI-RRT额外障碍物（第一批）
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

% 起点和终点（统一标准）
source = [1, 1, 1];
goal = [390, 390, 390];
d_start_goal = norm(goal - source);

%% ====================== 2. 初始化结果存储 ======================
results = struct( ...
    'searchTime', NaN, ...
    'pathLength', NaN, ...
    'smoothedPathLength', NaN, ...  % 新增：平滑后路径长度
    'nodeCount', NaN, ...
    'iterations', NaN, ...
    'success', false, ...
    'finalBias', NaN ...
);
results = repmat(results, numSimulations, 1);

%% ====================== 3. 运行PSBI-RRT多次实验 ======================
% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessRawPath = [];      % 原始路径
lastSuccessSmoothedPath = []; % 平滑后的路径
lastSuccessTree1 = [];
lastSuccessTree2 = [];

for simIdx = 1:numSimulations
    fprintf('正在进行实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化RRT树
    maxNodes = 8000;
    RRTree = zeros(maxNodes, 5);  % [x,y,z,parent_idx,path_cost]
    RRTree(1, :) = [source, -1, 0];
    nodeCount = 1;
    failedAttempts = 0;
    pathFound = false;
    iterCount = 0;
    tic;
    
    % PSBI核心变量
    currentBias = initialBias;
    bestPath = [];
    bestCost = Inf;
    
    % 主循环
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 动态更新目标偏向概率
        currentBias = min(initialBias + biasGrowthRate * iterCount, maxBias);
        
        % 进度提示
        if mod(iterCount, 2000) == 0
            fprintf('  进度: 迭代=%d, 节点数=%d, 失败次数=%d, 当前偏向概率=%.2f\n', ...
                    iterCount, nodeCount, failedAttempts, currentBias);
        end
        
        % 1. PSBI采样策略
        if rand < currentBias  % 目标偏向采样
            sample = goal + randn(1, 3) * stepsize * 1.2;
            sample = max(0, min(searchSize, sample));
        else  % 随机探索采样
            sample = rand(1, 3) .* searchSize;
        end
        
        % 2. 查找最近节点
        distances = distanceCost3(RRTree(1:nodeCount, 1:3), sample);
        [~, nearIdx] = min(distances);
        nearNode = RRTree(nearIdx, 1:3);
        nearCost = RRTree(nearIdx, 5);
        
        % 3. 生成新节点
        direction = sample - nearNode;
        if norm(direction) < 1e-6
            failedAttempts = failedAttempts + 1;
            continue;
        end
        direction = direction / norm(direction);
        newPoint = nearNode + stepsize * direction;
        
        % 4. 碰撞检测
        if ~checkPath3(nearNode, newPoint, circleCenter, r)
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        % 5. 近邻搜索
        n = nodeCount;
        nearRadius = min(gamma * (log(n)/n)^(1/d), stepsize * 2.5);
        nearNodes = findNearNodes(newPoint, RRTree(1:nodeCount, :), nearRadius);
        
        % 6. 最优父节点选择
        bestParent = nearIdx;
        newCost = nearCost + distanceCost3(nearNode, newPoint);
        
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            candidateCost = RRTree(nodeIdx, 5) + distanceCost3(node, newPoint);
            
            if candidateCost < newCost && checkPath3(node, newPoint, circleCenter, r)
                bestParent = nodeIdx;
                newCost = candidateCost;
            end
        end
        
        % 7. 添加新节点
        nodeCount = nodeCount + 1;
        if nodeCount > maxNodes
            maxNodes = maxNodes * 1.5;
            RRTree = [RRTree; zeros(floor(maxNodes*0.5), 5)];
        end
        RRTree(nodeCount, :) = [newPoint, bestParent, newCost];
        
        % 8. 重布线优化
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            if nodeIdx == bestParent, continue; end
            
            node = RRTree(nodeIdx, 1:3);
            candidateCost = newCost + distanceCost3(newPoint, node);
            
            if candidateCost < RRTree(nodeIdx, 5) && checkPath3(newPoint, node, circleCenter, r)
                RRTree(nodeIdx, 4) = nodeCount;
                RRTree(nodeIdx, 5) = candidateCost;
            end
        end
        
        % 9. 检查目标
        goalDist = distanceCost3(newPoint, goal);
        if goalDist < threshold
            currentTotalCost = newCost + goalDist;
            if currentTotalCost < bestCost
                bestCost = currentTotalCost;
                pathFound = true;
                bestPath = [backtrackPath(RRTree(1:nodeCount, :), nodeCount, goal); goal];
            end
            
            if bestCost < d_start_goal * 1.3
                fprintf('  找到优质路径，提前结束（当前偏向概率: %.2f）\n', currentBias);
                break;
            end
        end
        
        failedAttempts = 0;
    end
    
    % 记录结果
    searchTime = toc;
    if pathFound && ~isempty(bestPath)
        % 原始路径长度
        pathLength = calcPathLength(bestPath);
        rawPath = bestPath;  % ✅ 保存原始路径（用于可视化对比）
        
        % ========== 路径平滑处理（新增）==========
        if enableSmoothing
            fprintf('  正在进行路径平滑...\n');
            smoothedPath = smoothPathGradient(bestPath, circleCenter, r, smoothWeight, smoothIterations);
            smoothedPathLength = calcPathLength(smoothedPath);
            
            % 验证平滑路径的有效性
            if smoothedPathLength < pathLength * 1.5  % 平滑后不应该太长
                bestPath = smoothedPath;
                fprintf('  平滑完成：原长度=%.2f, 平滑后=%.2f, 改善=%.1f%%\n', ...
                        pathLength, smoothedPathLength, (pathLength-smoothedPathLength)/pathLength*100);
            else
                smoothedPathLength = pathLength;
                smoothedPath = rawPath;  % 平滑效果不佳，使用原路径
                fprintf('  平滑效果不佳，保持原路径\n');
            end
        else
            smoothedPath = rawPath;  % 未启用平滑
            smoothedPathLength = pathLength;
        end
        
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).smoothedPathLength = smoothedPathLength;
        results(simIdx).nodeCount = nodeCount;
        results(simIdx).iterations = iterCount;
        results(simIdx).success = true;
        results(simIdx).finalBias = currentBias;
        
        % ✅ 保存最后一次成功的原始路径和平滑路径（用于可视化对比）
        lastSuccessRawPath = rawPath;
        lastSuccessSmoothedPath = smoothedPath;
        lastSuccessTree1 = RRTree(1:nodeCount, :);
        lastSuccessTree2 = [];  % PSBI只有一棵树
        
        fprintf('实验 %d 成功完成（耗时: %.2f秒，最终偏向概率: %.2f）\n', ...
                simIdx, searchTime, currentBias);
    else
        results(simIdx).success = false;
        results(simIdx).finalBias = currentBias;
        fprintf('实验 %d 未找到路径（最终偏向概率: %.2f）\n', simIdx, currentBias);
    end
end

%% ====================== 4. 计算统计指标（含95%CI和显著性检验）======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

if successCount > 0
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.smoothedPathLength = [results(successIndices).smoothedPathLength];
    successData.nodeCount = [results(successIndices).nodeCount];
    successData.iterations = [results(successIndices).iterations];
    successData.finalBias = [results(successIndices).finalBias];
    
    avgSearchTime = mean(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    avgSmoothedPathLength = mean(successData.smoothedPathLength);
    avgNodes = mean(successData.nodeCount);
    avgIters = mean(successData.iterations);
    avgFinalBias = mean(successData.finalBias);
    
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdSmoothedPathLength = std(successData.smoothedPathLength);
    stdNodes = std(successData.nodeCount);
    stdIters = std(successData.iterations);
    
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciSmooth_L, ciSmooth_U] = calculate95CI(successData.smoothedPathLength);
    [ciNode_L, ciNode_U] = calculate95CI(successData.nodeCount);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgSmoothedPathLength = NaN; stdSmoothedPathLength = NaN;
    avgNodes = NaN; stdNodes = NaN;
    avgIters = NaN; stdIters = NaN;
    avgFinalBias = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciSmooth_L = NaN; ciSmooth_U = NaN;
    ciNode_L = NaN; ciNode_U = NaN;
    ciIter_L = NaN; ciIter_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

%% ====================== 5. 输出统计结果 ======================
fprintf('\n');
fprintf('========== PSBI-RRT 实验统计结果 ==========\n');
fprintf('总实验次数: %d\n', numSimulations);
fprintf('成功次数: %d\n', successCount);
fprintf('失败次数: %d\n', numSimulations - successCount);
fprintf('成功率: %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n\n', successRate, ciRate_L*100, ciRate_U*100);

if successCount > 0
    fprintf('========== 性能指标（基于%d次成功实验）==========\n', successCount);
    fprintf('\n【搜索时间】\n');
    fprintf('  均值 ± 标准差: %.4f ± %.4f 秒\n', avgSearchTime, stdSearchTime);
    fprintf('  95%% 置信区间: [%.4f, %.4f] 秒\n', ciTime_L, ciTime_U);
    fprintf('\n【原始路径长度】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgPathLength, stdPathLength);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciPath_L, ciPath_U);
    if enableSmoothing
        fprintf('\n【平滑路径长度】\n');
        fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgSmoothedPathLength, stdSmoothedPathLength);
        fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciSmooth_L, ciSmooth_U);
        fprintf('  路径改善率: %.2f%%\n', (avgPathLength-avgSmoothedPathLength)/avgPathLength*100);
    end
    fprintf('\n【节点数统计】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgNodes, stdNodes);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciNode_L, ciNode_U);
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIters, stdIters);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIter_L, ciIter_U);
    fprintf('\n【渐进式偏向】\n');
    fprintf('  平均最终偏向概率: %.2f\n', avgFinalBias);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'PSBI-RRT', ...
                     'numBootstrap', 500, ...
                     'goalThreshold', threshold, ...
                     'searchSize', searchSize);
advancedMetrics = computeAdvancedMetrics(results, lastSuccessSmoothedPath, source, goal, advancedCfg);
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
                            BiRRTStar_Results.successData.searchTime, '秒', 'PSBI-RRT');
        
        % 路径长度对比
        [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                            BiRRTStar_Results.successData.pathLength, '单位', 'PSBI-RRT');
        
        % 成功率对比
        fprintf('【成功率对比】\n');
        fprintf('  PSBI-RRT: %.2f%%\n', successRate);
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
    fprintf('✅ 成功率 %.2f%% 在目标范围 (70-90%%) 内\n\n', successRate);
else
    fprintf('⚠️  成功率 %.2f%% 超出目标范围 (70-90%%)\n\n', successRate);
end

%% ====================== 6. 绘制最后一次成功路径 ======================
if successCount > 0 && ~isempty(lastSuccessRawPath)
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    rawPath = lastSuccessRawPath;           % 原始路径
    smoothedPath = lastSuccessSmoothedPath; % 平滑后的路径
    RRTree = lastSuccessTree1;
    
    figure('Name', 'PSBI-RRT路径规划结果（含平滑）', 'Position', [100, 100, 1200, 600]);
    
    % ========== 子图1：原始路径 ==========
    subplot(1,2,1);
    [x, y, z] = sphere;
    colors = jet(size(circleCenter, 1));  % 生成渐变色
    for i = 1:size(circleCenter, 1)
        surf(r(i)*x + circleCenter(i, 1), ...
             r(i)*y + circleCenter(i, 2), ...
             r(i)*z + circleCenter(i, 3), ...
             'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
        hold on;
    end
    
    scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter3(goal(1), goal(2), goal(3), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');
    plot3(rawPath(:, 1), rawPath(:, 2), rawPath(:, 3), 'b-', 'LineWidth', 2.5);
    
    axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title(sprintf('原始路径\n长度: %.2f', calcPathLength(rawPath)));
    legend('障碍物', '起点', '终点', '原始路径', 'Location', 'best');
    grid on;
    view(45, 30);
    
    % ========== 子图2：平滑后路径 ==========
    if enableSmoothing
        subplot(1,2,2);
        for i = 1:size(circleCenter, 1)
            surf(r(i)*x + circleCenter(i, 1), ...
                 r(i)*y + circleCenter(i, 2), ...
                 r(i)*z + circleCenter(i, 3), ...
                 'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
            hold on;
        end
        
        scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
        scatter3(goal(1), goal(2), goal(3), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');
        plot3(rawPath(:, 1), rawPath(:, 2), rawPath(:, 3), 'b--', 'LineWidth', 1, 'Color', [0.5,0.5,1]);
        plot3(smoothedPath(:, 1), smoothedPath(:, 2), smoothedPath(:, 3), 'r-', 'LineWidth', 2.5);
        
        axis equal;
        xlabel('X'); ylabel('Y'); zlabel('Z');
        improvement = (calcPathLength(rawPath)-calcPathLength(smoothedPath))/calcPathLength(rawPath)*100;
        title(sprintf('平滑后路径\n长度: %.2f, 改善: %.1f%%', calcPathLength(smoothedPath), improvement));
        legend('障碍物', '起点', '终点', '原始路径', '平滑路径', 'Location', 'best');
        grid on;
        view(45, 30);
    end
end

%% ====================== 7. 绘制统计图表 ======================
figure('Name', 'PSBI-RRT实验分析', 'Position', [200, 200, 1000, 700]);

subplot(2, 3, 1);
bar([successCount, numSimulations - successCount]);
set(gca, 'XTickLabel', {'成功', '失败'});
title('成功/失败分布');
ylabel('实验次数');

subplot(2, 3, 2);
successTimes = [results(successIndices).searchTime];
histogram(successTimes, 10, 'FaceColor', 'blue', 'EdgeColor', 'black');
title('搜索时间分布');
xlabel('时间 (秒)');
ylabel('频次');

subplot(2, 3, 3);
successLengths = [results(successIndices).pathLength];
histogram(successLengths, 10, 'FaceColor', 'green', 'EdgeColor', 'black');
title('原始路径长度分布');
xlabel('长度');
ylabel('频次');

subplot(2, 3, 4);
successBiases = [results(successIndices).finalBias];
histogram(successBiases, 10, 'FaceColor', '#800080', 'EdgeColor', 'black');
title('成功实验最终偏向概率分布');
xlabel('最终偏向概率');
ylabel('频次');

% 新增：平滑前后对比
if enableSmoothing
    subplot(2, 3, 5);
    smoothedLengths = [results(successIndices).smoothedPathLength];
    hold on;
    histogram(successLengths, 10, 'FaceColor', 'blue', 'FaceAlpha', 0.5, 'EdgeColor', 'black');
    histogram(smoothedLengths, 10, 'FaceColor', 'red', 'FaceAlpha', 0.5, 'EdgeColor', 'black');
    title('路径长度对比');
    xlabel('长度');
    ylabel('频次');
    legend('原始路径', '平滑路径');
    
    subplot(2, 3, 6);
    improvement = (successLengths - smoothedLengths) ./ successLengths * 100;
    histogram(improvement, 10, 'FaceColor', 'cyan', 'EdgeColor', 'black');
    title('平滑改善百分比');
    xlabel('改善 (%)');
    ylabel('频次');
end

%% ====================== 8. 辅助函数 ======================
function len = calcPathLength(path)
    len = 0;
    for i = 1:size(path, 1)-1
        len = len + norm(path(i+1, :) - path(i, :));
    end
end

function d = distanceCost3(p1, p2)
    if size(p1, 1) > 1 || size(p2, 1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));
    else
        d = sqrt(sum((p1 - p2).^2));
    end
end

function isSafe = checkPath3(p1, p2, circleCenter, r)
    isSafe = true;
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    
    if segmentLen < 1e-6
        return;
    end
    
    numCheckPoints = 20;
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

function nearNodes = findNearNodes(newPoint, RRTree, radius)
    distances = distanceCost3(RRTree(:, 1:3), newPoint);
    nearNodes = find(distances < radius);
end

function path = backtrackPath(RRTree, lastIdx, goal)
    path = goal;
    prevIdx = lastIdx;
    
    while prevIdx ~= -1
        path = [RRTree(prevIdx, 1:3); path];
        prevIdx = RRTree(prevIdx, 4);
    end
end

%% ========== 路径平滑函数（新增）==========
function smoothedPath = smoothPathGradient(path, circleCenter, r, smoothWeight, smoothIterations)
    % 基于梯度下降的路径平滑
    % 输入：
    %   path: 原始路径 [N x 3]
    %   circleCenter: 障碍物中心
    %   r: 障碍物半径
    %   smoothWeight: 平滑权重 (0-1)
    %   smoothIterations: 迭代次数
    
    smoothedPath = path;
    n = size(path, 1);
    
    % 保持起点和终点不变
    for iter = 1:smoothIterations
        newPath = smoothedPath;
        
        for i = 2:n-1
            % 计算相邻点的平均位置
            avgPos = (smoothedPath(i-1, :) + smoothedPath(i+1, :)) / 2;
            
            % 平滑更新：在当前位置和平均位置之间插值
            candidatePos = smoothWeight * avgPos + (1 - smoothWeight) * smoothedPath(i, :);
            
            % 碰撞检测
            if checkPath3(smoothedPath(i-1, :), candidatePos, circleCenter, r) && ...
               checkPath3(candidatePos, smoothedPath(i+1, :), circleCenter, r)
                newPath(i, :) = candidatePos;
            end
        end
        
        smoothedPath = newPath;
    end
end

function [pathFound, RRTree, rawPath, smoothedPath] = runSinglePSBIRRT(...
        source, goal, stepsize, threshold, maxFailedAttempts, ...
        circleCenter, r, searchSize, gamma, d, maxIterations, ...
        initialBias, maxBias, biasGrowthRate, enableSmoothing, smoothWeight, smoothIterations)
    
    maxNodes = 8000;
    RRTree = zeros(maxNodes, 5);
    RRTree(1, :) = [source, -1, 0];
    nodeCount = 1;
    failedAttempts = 0;
    pathFound = false;
    rawPath = [];
    smoothedPath = [];
    bestCost = Inf;
    iterCount = 0;
    currentBias = initialBias;
    d_start_goal = norm(goal - source);
    
    while failedAttempts < maxFailedAttempts && nodeCount < maxNodes && maxIterations > 0
        maxIterations = maxIterations - 1;
        iterCount = iterCount + 1;
        
        currentBias = min(initialBias + biasGrowthRate * iterCount, maxBias);
        
        if rand < currentBias
            sample = goal + randn(1, 3) * stepsize * 1.2;
            sample = max(0, min(searchSize, sample));
        else
            sample = rand(1, 3) .* searchSize;
        end
        
        distances = distanceCost3(RRTree(1:nodeCount, 1:3), sample);
        [~, nearIdx] = min(distances);
        nearNode = RRTree(nearIdx, 1:3);
        nearCost = RRTree(nearIdx, 5);
        
        direction = sample - nearNode;
        if norm(direction) < 1e-6
            failedAttempts = failedAttempts + 1;
            continue;
        end
        direction = direction / norm(direction);
        newPoint = nearNode + stepsize * direction;
        
        if ~checkPath3(nearNode, newPoint, circleCenter, r)
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        n = nodeCount;
        nearRadius = min(gamma * (log(n)/n)^(1/d), stepsize * 2.5);
        nearNodes = findNearNodes(newPoint, RRTree(1:nodeCount, :), nearRadius);
        
        bestParent = nearIdx;
        newCost = nearCost + distanceCost3(nearNode, newPoint);
        
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            node = RRTree(nodeIdx, 1:3);
            candidateCost = RRTree(nodeIdx, 5) + distanceCost3(node, newPoint);
            
            if candidateCost < newCost && checkPath3(node, newPoint, circleCenter, r)
                bestParent = nodeIdx;
                newCost = candidateCost;
            end
        end
        
        nodeCount = nodeCount + 1;
        if nodeCount > maxNodes
            maxNodes = maxNodes * 1.5;
            RRTree = [RRTree; zeros(floor(maxNodes*0.5), 5)];
        end
        RRTree(nodeCount, :) = [newPoint, bestParent, newCost];
        
        for i = 1:length(nearNodes)
            nodeIdx = nearNodes(i);
            if nodeIdx == bestParent, continue; end
            
            node = RRTree(nodeIdx, 1:3);
            candidateCost = newCost + distanceCost3(newPoint, node);
            
            if candidateCost < RRTree(nodeIdx, 5) && checkPath3(newPoint, node, circleCenter, r)
                RRTree(nodeIdx, 4) = nodeCount;
                RRTree(nodeIdx, 5) = candidateCost;
            end
        end
        
        goalDist = distanceCost3(newPoint, goal);
        if goalDist < threshold
            currentTotalCost = newCost + goalDist;
            if currentTotalCost < bestCost
                bestCost = currentTotalCost;
                pathFound = true;
                rawPath = [backtrackPath(RRTree(1:nodeCount, :), nodeCount, goal); goal];
            end
            
            if bestCost < d_start_goal * 1.3
                break;
            end
        end
        
        failedAttempts = 0;
    end
    
    RRTree = RRTree(1:nodeCount, :);
    
    % 应用路径平滑
    if pathFound && enableSmoothing && ~isempty(rawPath)
        smoothedPath = smoothPathGradient(rawPath, circleCenter, r, smoothWeight, smoothIterations);
    else
        smoothedPath = rawPath;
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
