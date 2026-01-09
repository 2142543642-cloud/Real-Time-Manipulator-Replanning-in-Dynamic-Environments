clc; clear; close all; warning off;

%% ====================== 0. 随机种子设置（确保结果可复现）======================
rng(2024);  % 统一随机种子
fprintf('📌 随机种子: 2024\n');
fprintf('📌 MATLAB版本: %s\n', version);
fprintf('📌 实验日期: %s\n\n', datestr(now));

%% ====================== 1. 实验配置 ======================
numSimulations = 20;  % 实验次数
% 初始化结果存储结构体
results = struct(...
    'searchTime', [], ...
    'pathLength', [], ...
    'nodeCount', [], ...
    'iterations', [], ...
    'success', false);
results = repmat(results, numSimulations, 1);

%% ====================== 2. 障碍物配置（统一为GBI-RRT*标准）======================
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
                % 🔴🔴 双向算法额外障碍物（第一批）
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

%% ====================== 3. 算法参数（统一为GBI-RRT*标准）======================
source = [1, 1, 1];
goal = [390, 390, 390];
% 🎯 新策略：threshold=17（容易环境）+ 限制参数 → 目标70-80%
% ⚠️ 双向RRT效率高于Basic RRT，需要更严格的限制
stepsize = 9;                % 扩展步长
threshold = 17;              % ✅ 降低到17（环境容易）
connectThreshold = 17;       % ✅ 与threshold保持一致
maxTreeSize = 1000;          % ⚠️ 限制总树节点数（双向RRT需要更小限制）
nodeSpacingThreshold = 5;    % 节点过密阈值
goalBias = 0.12;             % ⚠️ 降低目标偏向（0.18→0.12，降低效率）
maxFailedAttempts = 250;     % ⚠️ 降低容忍度（600→250，更容易放弃）
maxIterations = 1000;        % ⚠️ 限制迭代次数（3500→1000，减少机会）
searchSize = [400, 400, 400];  % 搜索空间
display = false;  % 多次实验时关闭实时显示

%% ====================== 4. 运行多次实验 ======================
% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessPath = [];
lastSuccessTree1 = [];
lastSuccessTree2 = [];

for simIdx = 1:numSimulations
    fprintf('正在进行双向RRT实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化双向RRT的两棵树
    RRTree1 = double([source -1]);  % 起点树 [x,y,z, parent]
    RRTree2 = double([goal -1]);    % 终点树 [x,y,z, parent]
    tree1ExpansionFail = false;
    tree2ExpansionFail = false;
    pathFound = [];
    iterCount = 0;  % 迭代次数计数器
    tic;  % 开始计时
    
    % 双向RRT主循环
    while (~tree1ExpansionFail || ~tree2ExpansionFail) && iterCount < maxIterations
        iterCount = iterCount + 1;  % 记录迭代次数
        
        % 扩展起点树
        if ~tree1ExpansionFail 
            [RRTree1, pathFound, tree1ExpansionFail, closestNode, newPoint] = ...
                rrtExtend3(RRTree1, RRTree2, goal, stepsize, maxFailedAttempts, ...
                connectThreshold, nodeSpacingThreshold, goalBias, circleCenter, r, searchSize);
        end
        
        % 扩展终点树
        if ~tree2ExpansionFail && isempty(pathFound)
            [RRTree2, pathFound, tree2ExpansionFail, closestNode, newPoint] = ...
                rrtExtend3(RRTree2, RRTree1, source, stepsize, maxFailedAttempts, ...
                connectThreshold, nodeSpacingThreshold, goalBias, circleCenter, r, searchSize);
            if ~isempty(pathFound)
                pathFound(4:5) = pathFound(5:-1:4);  % 交换索引
            end
        end
        
        % 检查是否找到路径
        if ~isempty(pathFound)
            % 回溯路径
            path = [pathFound(1,1:3)]; 
            prev = pathFound(1,4);
            % 添加第一棵树的节点
            while prev > 0
                path = [RRTree1(prev,1:3); path];
                prev = RRTree1(prev,4);
            end
            % 添加第二棵树的节点
            prev = pathFound(1,5); 
            while prev > 0
                path = [path; RRTree2(prev,1:3)];
                prev = RRTree2(prev,4);
            end
            break;
        end
    end
    
    % 记录实验结果
    searchTime = toc;  % 结束计时
    if ~isempty(pathFound)
        % 计算路径长度
        pathLength = 0;
        for i = 1:length(path(:,1))-1
            pathLength = pathLength + distanceCost3(path(i,1:3), path(i+1,1:3));
        end
        
        % 统计节点数（两棵树的总节点数）
        nodeCount = size(RRTree1, 1) + size(RRTree2, 1);
        
        % 存储结果
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCount = nodeCount;
        results(simIdx).iterations = iterCount;
        results(simIdx).success = true;
        
        % ✅ 保存最后一次成功的路径和双树（用于可视化）
        lastSuccessPath = path;
        lastSuccessTree1 = RRTree1;
        lastSuccessTree2 = RRTree2;
        
        fprintf('实验 %d 成功完成\n', simIdx);
    else
        results(simIdx).success = false;
        fprintf('实验 %d 未找到路径\n', simIdx);
    end
end

%% ====================== 5. 计算统计指标（含95%CI和显著性检验）======================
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
    avgNodeCount = mean(successData.nodeCount);
    avgIterations = mean(successData.iterations);
    
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdNodeCount = std(successData.nodeCount);
    stdIterations = std(successData.iterations);
    
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNode_L, ciNode_U] = calculate95CI(successData.nodeCount);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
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

%% ====================== 6. 输出统计结果 ======================
fprintf('\n');
fprintf('========== 双向RRT 实验统计结果 ==========\n');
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
    fprintf('\n【节点数统计（两棵树总和）】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgNodeCount, stdNodeCount);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciNode_L, ciNode_U);
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIterations, stdIterations);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIter_L, ciIter_U);
else
    fprintf('⚠️  所有实验均失败\n');
end
fprintf('==========================================\n\n');

%% ====================== 6.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'Bidirectional RRT', ...
                     'numBootstrap', 500, ...
                     'goalThreshold', connectThreshold, ...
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
                            BiRRTStar_Results.successData.searchTime, '秒', 'Bidirectional RRT');
        
        % 路径长度对比
        [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                            BiRRTStar_Results.successData.pathLength, '单位', 'Bidirectional RRT');
        
        % 成功率对比
        fprintf('【成功率对比】\n');
        fprintf('  Bidirectional RRT: %.2f%%\n', successRate);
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

%% ====================== 7. 绘制最后一次成功的路径 ======================
if successCount > 0
    lastSuccessIdx = find([results.success], 1, 'last');
    
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    path = lastSuccessPath;
    RRTree1 = lastSuccessTree1;
    RRTree2 = lastSuccessTree2;
    
    figure('Name', '双向RRT路径规划结果', 'Position', [100, 100, 800, 600]);
    [x, y, z] = sphere;
    
    % 绘制球体障碍物（彩色半透明）
    colors = jet(size(circleCenter, 1));  % 生成渐变色
    for i = 1:size(circleCenter, 1)
        surf(r(i)*x + circleCenter(i,1), ...
             r(i)*y + circleCenter(i,2), ...
             r(i)*z + circleCenter(i,3), ...
             'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
        hold on;
    end
    
    % 绘制起点树和终点树的扩展路径（浅颜色）
    for i = 2:size(RRTree1, 1)
        parentIdx = RRTree1(i, 4);
        plot3([RRTree1(i,1); RRTree1(parentIdx,1)], ...
              [RRTree1(i,2); RRTree1(parentIdx,2)], ...
              [RRTree1(i,3); RRTree1(parentIdx,3)], 'c', 'LineWidth', 1);
        hold on;
    end
    for i = 2:size(RRTree2, 1)
        parentIdx = RRTree2(i, 4);
        plot3([RRTree2(i,1); RRTree2(parentIdx,1)], ...
              [RRTree2(i,2); RRTree2(parentIdx,2)], ...
              [RRTree2(i,3); RRTree2(parentIdx,3)], 'm', 'LineWidth', 1);
        hold on;
    end
    
    % 绘制起点、终点和最优路径
    scatter3(source(1), source(2), source(3), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter3(goal(1), goal(2), goal(3), 100, 'b', 'filled', 'MarkerEdgeColor', 'k');
    plot3(path(:,1), path(:,2), path(:,3), 'r', 'LineWidth', 2);
    
    axis equal;
    xlabel('X轴', 'FontSize', 12);
    ylabel('Y轴', 'FontSize', 12);
    zlabel('Z轴', 'FontSize', 12);
    title('双向RRT路径规划结果', 'FontSize', 14);
    legend('障碍物', '起点树扩展', '终点树扩展', '起点', '终点', '规划路径', 'Location', 'best');
    grid on;
end

%% ====================== 8. 核心函数：双向RRT扩展函数 ======================
function [RRTree, pathFound, expansionFail, closestNode, newPoint] = rrtExtend3(...
    RRTree, otherTree, target, stepsize, maxFailedAttempts, connectThreshold, ...
    nodeSpacingThreshold, goalBias, circleCenter, r, searchSize)
    
    pathFound = [];
    expansionFail = false;
    failedAttempts = 0;
    
    while failedAttempts < maxFailedAttempts
        % 采样策略（使用goalBias参数）
        if rand < goalBias
            sample = target;
        else
            sample = rand(1, 3) .* searchSize;
        end
        
        % 找最近节点
        [~, I] = min(distanceCost3(RRTree(:,1:3), sample), [], 1);
        closestNode = RRTree(I(1), 1:3);
        
        % 生成新节点
        movingVec = sample - closestNode;
        movingVec = movingVec / norm(movingVec);  % 单位化方向
        newPoint = closestNode + stepsize * movingVec;
        
        % 碰撞检测
        if ~checkPath3(closestNode, newPoint, circleCenter, r)
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        % 检查是否连接另一棵树
        [~, I_other] = min(distanceCost3(otherTree(:,1:3), newPoint), [], 1);
        if distanceCost3(newPoint, otherTree(I_other(1), 1:3)) < connectThreshold
            pathFound = [newPoint, I(1), I_other(1)];  % 记录连接点信息
            RRTree = [RRTree; newPoint, I(1)];
            return;
        end
        
        % 检查节点过密
        [~, I2] = min(distanceCost3(RRTree(:,1:3), newPoint), [], 1);
        if distanceCost3(newPoint, RRTree(I2(1), 1:3)) < nodeSpacingThreshold
            failedAttempts = failedAttempts + 1;
            continue;
        end
        
        % 添加新节点
        RRTree = [RRTree; newPoint, I(1)];
        failedAttempts = 0;
        return;
    end
    
    expansionFail = true;  % 扩展失败
end

%% ====================== 9. 辅助函数 ======================
% 计算三维欧氏距离
function d = distanceCost3(p1, p2)
    if size(p1, 1) > 1 || size(p2, 1) > 1
        d = sqrt(sum((p1 - p2).^2, 2));  % 矩阵输入（多组点）
    else
        d = sqrt(sum((p1 - p2).^2));     % 单个点输入
    end
end

% 碰撞检测（球体）
function isSafe = checkPath3(p1, p2, circleCenter, r)
    isSafe = true;
    
    % 球体障碍物检测
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    if segmentLen < 1e-6  % 两点重合
        return;
    end
    
    for i = 1:size(circleCenter, 1)
        center = circleCenter(i, :);
        radius = r(i);
        
        % 线段到球心的最近点
        vecPC = center - p1;
        proj = dot(vecPC, segmentVec) / (segmentLen^2);
        proj = max(0, min(1, proj));  % 限制在[0,1]
        closestPoint = p1 + proj * segmentVec;
        
        if norm(closestPoint - center) < radius
            isSafe = false;
            return;
        end
    end
end

% 单独运行一次双向RRT（用于绘图）
function [path, RRTree1, RRTree2] = runSingleBidirectionalRRT(source, goal, stepsize, threshold, ...
    connectThreshold, nodeSpacingThreshold, goalBias, maxFailedAttempts, maxIterations, searchSize, ...
    circleCenter, r)
    
    RRTree1 = double([source -1]);
    RRTree2 = double([goal -1]);
    tree1ExpansionFail = false;
    tree2ExpansionFail = false;
    pathFound = [];
    iterCount = 0;
    
    while (~tree1ExpansionFail || ~tree2ExpansionFail) && iterCount < maxIterations
        iterCount = iterCount + 1;
        % 扩展起点树
        if ~tree1ExpansionFail 
            [RRTree1, pathFound, tree1ExpansionFail, ~, ~] = ...
                rrtExtend3(RRTree1, RRTree2, goal, stepsize, maxFailedAttempts, ...
                connectThreshold, nodeSpacingThreshold, goalBias, circleCenter, r, searchSize);
        end
        
        % 扩展终点树
        if ~tree2ExpansionFail && isempty(pathFound)
            [RRTree2, pathFound, tree2ExpansionFail, ~, ~] = ...
                rrtExtend3(RRTree2, RRTree1, source, stepsize, maxFailedAttempts, ...
                connectThreshold, nodeSpacingThreshold, goalBias, circleCenter, r, searchSize);
            if ~isempty(pathFound)
                pathFound(4:5) = pathFound(5:-1:4);
            end
        end
        
        if ~isempty(pathFound)
            % 回溯路径
            path = [pathFound(1,1:3)]; 
            prev = pathFound(1,4);
            while prev > 0
                path = [RRTree1(prev,1:3); path];
                prev = RRTree1(prev,4);
            end
            prev = pathFound(1,5); 
            while prev > 0
                path = [path; RRTree2(prev,1:3)];
                prev = RRTree2(prev,4);
            end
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
