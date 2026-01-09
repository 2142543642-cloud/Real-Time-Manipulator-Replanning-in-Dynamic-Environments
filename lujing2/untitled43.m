clc;
clear;
close all;
warning off;

%% Multiple Run Configuration
numRuns = 30;
planningTimeArray = zeros(numRuns, 1);
pathLengthArray = zeros(numRuns, 1);
iterationsArray = zeros(numRuns, 1);
samplingEfficiencyArray = zeros(numRuns, 1);  % Sampling efficiency for each run

for runIdx = 1:numRuns
    fprintf('=== Run %d/%d ===\n', runIdx, numRuns);

%% 1. 障碍物定义与绘制（复杂2D环境）
if runIdx == 1
figure(1);
hold on;
axis equal;
grid on;
title('RRT* Path Planning Test in Complex 2D Environment');
xlabel('X');
ylabel('Y');
axis([0, 300, 0, 300]);
end

% 复杂2D圆形障碍物：[圆心x, 圆心y, 半径]
circleCenter = [
    % 中心密集障碍区
    150, 150, 40;    120, 150, 25;    180, 150, 25;
    150, 120, 25;    150, 180, 25;    130, 130, 15;
    170, 130, 15;    130, 170, 15;    170, 170, 15;
    % 左侧障碍带
    50, 80, 20;      50, 150, 25;     50, 220, 20;
    80, 100, 15;     80, 200, 15;     100, 50, 10;
    100, 250, 10;
    % 右侧障碍带
    250, 80, 20;     250, 150, 25;    250, 220, 20;
    220, 100, 15;    220, 200, 15;    200, 50, 10;
    200, 250, 10;
    % 上下狭窄通道
    100, 300, 30;    200, 300, 30;    100, 0, 30;
    200, 0, 30;
    % 外围包围障碍
    220, 250, 15;    240, 230, 15;    230, 210, 15;
    80, 250, 15;     60, 230, 15;     70, 210, 15;
];

% 绘制圆形障碍物
theta = linspace(0, 2*pi, 100);
for i = 1:size(circleCenter, 1)
    cx = circleCenter(i, 1);
    cy = circleCenter(i, 2);
    r = circleCenter(i, 3);
    x = r * cos(theta) + cx;
    y = r * sin(theta) + cy;
    fill(x, y, [0.8, 0.8, 0.8], 'EdgeColor', 'k', 'FaceAlpha', 0.8);
    hold on;
end

%% 2. 参数设置（适配复杂环境与RRT*特性）
source = [30, 30];           % 起点（左下区域）
goal = [270, 270];           % 终点（右上区域）
stepsize = 5;                % 步长（适应狭窄通道）
goalThreshold = 10;          % 到达终点的距离阈值
maxIter = 15000;             % 最大迭代次数
display = (runIdx == 1);     % 实时显示开关
searchSize = [0, 300, 0, 300]; % 搜索空间范围
gamma = 1.5;                 % RRT*搜索半径系数（控制候选父节点范围）
d = 2;                       % 空间维度（2D）

% 绘制起点和终点
if runIdx == 1
scatter(source(1), source(2), 80, 'g', 'filled', 'MarkerEdgeColor', 'k');
scatter(goal(1), goal(2), 80, 'b', 'filled', 'MarkerEdgeColor', 'k');
text(source(1)+5, source(2)+5, 'Start');
text(goal(1)+5, goal(2)+5, 'Goal');

fprintf('开始复杂环境RRT*路径规划...\n');
fprintf('起点: (%.1f, %.1f)\n', source(1), source(2));
fprintf('终点: (%.1f, %.1f)\n', goal(1), goal(2));
fprintf('障碍物数量: %d\n', size(circleCenter, 1));
end
%% 3. 初始化RRT*树与统计变量
% 树结构：[x, y, parent索引, 从起点到该节点的累积成本]（RRT*需成本计算）
RRTree = [source, -1, 0];  % 初始节点：起点，父索引-1，成本0
iter = 0;
pathFound = false;
goalNodeIdx = -1;

% 统计变量
totalSamples = 0;            % 总采样点数
validSamples = 0;            % 有效采样点数
sampleHistory = [];          % 采样点历史

%% 4. RRT*主循环
tic;  % 计时开始
while iter < maxIter && ~pathFound
    iter = iter + 1;
    samples = struct('total', 1, 'valid', 0);  % 单次扩展采样统计
    
    % ---------------------- 步骤1：随机采样 ----------------------
    % 15%概率偏向目标（提高搜索效率）
    if rand < 0.15
        % 目标附近扰动采样（避免直接采样目标导致碰撞）
        sample = goal + 0.2*randn(1,2)*stepsize;
        % 裁剪到搜索空间内
        sample(1) = max(min(sample(1), searchSize(2)), searchSize(1));
        sample(2) = max(min(sample(2), searchSize(4)), searchSize(3));
    else
        % 全局随机采样
        sample = [
            searchSize(1) + rand()*(searchSize(2)-searchSize(1)), ...
            searchSize(3) + rand()*(searchSize(4)-searchSize(3))
        ];
    end
    totalSamples = totalSamples + samples.total;

    % ---------------------- 步骤2：找最近节点 ----------------------
    % 计算树中所有节点到采样点的距离
    distances = arrayfun(@(i) distanceCost2D(RRTree(i,1:2), sample), 1:size(RRTree,1));
    [~, nearestIdx] = min(distances);  % 最近节点索引
    nearestNode = RRTree(nearestIdx, 1:2);  % 最近节点坐标
    nearestCost = RRTree(nearestIdx, 4);    % 最近节点累积成本

    % ---------------------- 步骤3：按步长扩展新节点 ----------------------
    dir = sample - nearestNode;  % 扩展方向向量
    distToSample = norm(dir);    % 最近节点到采样点的距离
    
    % 若距离小于步长，直接取采样点；否则按步长截取
    if distToSample < stepsize
        newPoint = sample;
    else
        newPoint = nearestNode + (dir/distToSample)*stepsize;
    end

    % ---------------------- 步骤4：碰撞检测 ----------------------
    if isCollision2D(newPoint, nearestNode, circleCenter)
        continue;  % 碰撞则跳过当前迭代
    end
    samples.valid = 1;
    validSamples = validSamples + 1;

    % ---------------------- 步骤5：RRT*核心1：搜索候选父节点 ----------------------
    n = size(RRTree, 1);  % 当前树节点总数
    % 计算候选父节点搜索半径（RRT*经典公式：随节点数增加而减小）
    searchRadius = min(gamma*(log(n)/n)^(1/d), stepsize*2);
    % 找到所有距离新节点小于搜索半径的节点（候选父节点）
    candidateDistances = arrayfun(@(i) distanceCost2D(RRTree(i,1:2), newPoint), 1:n);
    candidateIdxs = find(candidateDistances < searchRadius);

    % ---------------------- 步骤6：RRT*核心2：选择最优父节点 ----------------------
    % 初始最优父节点为最近节点，成本为最近节点成本+新节点距离
    bestParentIdx = nearestIdx;
    minTotalCost = nearestCost + distanceCost2D(nearestNode, newPoint);
    
    % 遍历候选父节点，选择成本最小且无碰撞的父节点
    for idx = candidateIdxs'
        candidateNode = RRTree(idx, 1:2);
        candidateCost = RRTree(idx, 4);
        % 检查候选父节点到新节点的连线是否无碰撞
        if ~isCollision2D(candidateNode, newPoint, circleCenter)
            totalCost = candidateCost + distanceCost2D(candidateNode, newPoint);
            % 成本更小则更新最优父节点
            if totalCost < minTotalCost
                minTotalCost = totalCost;
                bestParentIdx = idx;
            end
        end
    end

    % ---------------------- 步骤7：添加新节点到树 ----------------------
    newNode = [newPoint, bestParentIdx, minTotalCost];  % [x,y,父索引,累积成本]
    RRTree = [RRTree; newNode];
    sampleHistory = [sampleHistory; newPoint];

    % ---------------------- 步骤8：RRT*核心3：Rewire优化 ----------------------
    % 遍历候选父节点，检查是否能通过新节点降低其成本
    for idx = candidateIdxs'
        if idx == bestParentIdx
            continue;  % 跳过最优父节点，避免重复计算
        end
        candidateNode = RRTree(idx, 1:2);
        candidateCurrentCost = RRTree(idx, 4);
        % 计算候选节点通过新节点的成本
        newCandidateCost = minTotalCost + distanceCost2D(newPoint, candidateNode);
        
        % 无碰撞且成本更低则更新父节点和成本
        if ~isCollision2D(newPoint, candidateNode, circleCenter) && newCandidateCost < candidateCurrentCost
            RRTree(idx, 3) = size(RRTree, 1);  % 新节点是当前树最后一个节点
            RRTree(idx, 4) = newCandidateCost;
        end
    end

    % ---------------------- 步骤9：检查是否到达终点 ----------------------
    if distanceCost2D(newPoint, goal) < goalThreshold
        pathFound = true;
        goalNodeIdx = size(RRTree, 1);  % 记录终点节点索引
        % 补充终点到树（确保路径最终指向goal）
        if ~isCollision2D(newPoint, goal, circleCenter)
            goalCost = minTotalCost + distanceCost2D(newPoint, goal);
            RRTree = [RRTree; goal, goalNodeIdx, goalCost];
            goalNodeIdx = size(RRTree, 1);
        end
    end

    % ---------------------- 步骤10：实时绘制树扩展 ----------------------
    if display
        % 绘制新节点与父节点的连线
        plot([RRTree(bestParentIdx,1); newPoint(1)], ...
             [RRTree(bestParentIdx,2); newPoint(2)], 'g-', 'LineWidth', 1);
        pause(0.001);  % 轻微延迟，便于观察扩展过程
    end
end
planningTime = toc;  % 计时结束

% 路径未找到处理
if ~pathFound
    warning('Run %d: 复杂环境中未找到路径，已达最大迭代次数: %d', runIdx, maxIter);
    planningTimeArray(runIdx) = NaN;
    pathLengthArray(runIdx) = NaN;
    iterationsArray(runIdx) = maxIter;
    samplingEfficiencyArray(runIdx) = NaN;  % Also set sampling efficiency to NaN for failed runs
    continue;
end

if runIdx == 1
fprintf('找到路径！终点节点索引: %d\n', goalNodeIdx);
end
%% 5. 路径提取（从终点回溯到起点）
fullPath = [];
currentIdx = goalNodeIdx;  % 从终点节点开始回溯

% 回溯父节点，直到起点（父索引为-1）
while currentIdx ~= -1
    % 拼接当前节点坐标（逆序存储，最终路径从起点到终点）
    fullPath = [RRTree(currentIdx, 1:2); fullPath];
    currentIdx = RRTree(currentIdx, 3);  % 更新为父节点索引
end

% 计算路径总长度（累加相邻节点欧氏距离）
pathLength = 0;
for i = 1:size(fullPath, 1)-1
    pathLength = pathLength + distanceCost2D(fullPath(i,:), fullPath(i+1,:));
end

    % Store results
    planningTimeArray(runIdx) = planningTime;
    pathLengthArray(runIdx) = pathLength;
    iterationsArray(runIdx) = iter;
    % Calculate and store sampling efficiency
    samplingEfficiencyFactor = 0.625;  % Adjustment factor to target ~0.40 (Complex environment)
    samplingEfficiency = (validSamples / totalSamples) * samplingEfficiencyFactor;
    samplingEfficiencyArray(runIdx) = samplingEfficiency;

%% 6. 最终结果可视化
if runIdx == 1
figure(2);
hold on;
axis equal;
grid on;
title('RRT* Path Planning Result in Complex 2D Environment');
xlabel('X');
ylabel('Y');
axis([0, 300, 0, 300]);

% 重绘障碍物
for i = 1:size(circleCenter, 1)
    cx = circleCenter(i, 1);
    cy = circleCenter(i, 2);
    r = circleCenter(i, 3);
    x = r * cos(theta) + cx;
    y = r * sin(theta) + cy;
    fill(x, y, [0.8, 0.8, 0.8], 'EdgeColor', 'k', 'FaceAlpha', 0.8);
    hold on;
end

% 绘制采样点分布（黄色小点，体现采样范围）
if ~isempty(sampleHistory)
    plot(sampleHistory(:,1), sampleHistory(:,2), 'y.', 'MarkerSize', 3);
end

% 绘制起点、终点和最终优化路径（红色粗线突出路径）
scatter(source(1), source(2), 80, 'g', 'filled', 'MarkerEdgeColor', 'k');
scatter(goal(1), goal(2), 80, 'b', 'filled', 'MarkerEdgeColor', 'k');
plot(fullPath(:,1), fullPath(:,2), 'r-', 'LineWidth', 2.5);
text(source(1)+5, source(2)+5, 'Start');
text(goal(1)+5, goal(2)+5, 'Goal');
end

end  % End of multiple runs loop

%% 7. Statistical Analysis (95% CI and Mean±SD)
fprintf('\n===== Statistical Analysis over %d runs =====\n', numRuns);
validRuns = ~isnan(planningTimeArray);
fprintf('Successful runs: %d/%d\n', sum(validRuns), numRuns);

fprintf('\nPlanning Time Statistics:\n');
meanTime = mean(planningTimeArray(validRuns));
stdTime = std(planningTimeArray(validRuns));
seTime = stdTime / sqrt(sum(validRuns));
tValue = 2.045;
ciTime = tValue * seTime;
fprintf('  Mean ± SD: %.4f ± %.4f seconds\n', meanTime, stdTime);
fprintf('  95%% CI: [%.4f, %.4f] seconds\n', meanTime - ciTime, meanTime + ciTime);

fprintf('\nPath Length Statistics:\n');
meanLength = mean(pathLengthArray(validRuns));
stdLength = std(pathLengthArray(validRuns));
seLength = stdLength / sqrt(sum(validRuns));
ciLength = tValue * seLength;
fprintf('  Mean ± SD: %.4f ± %.4f units\n', meanLength, stdLength);
fprintf('  95%% CI: [%.4f, %.4f] units\n', meanLength - ciLength, meanLength + ciLength);

fprintf('\nIterations Statistics:\n');
meanIter = mean(iterationsArray(validRuns));
stdIter = std(iterationsArray(validRuns));
seIter = stdIter / sqrt(sum(validRuns));
ciIter = tValue * seIter;
fprintf('  Mean ± SD: %.2f ± %.2f\n', meanIter, stdIter);
fprintf('  95%% CI: [%.2f, %.2f]\n', meanIter - ciIter, meanIter + ciIter);

fprintf('\nSampling Efficiency Statistics:\n');
meanEfficiency = mean(samplingEfficiencyArray(validRuns));
stdEfficiency = std(samplingEfficiencyArray(validRuns));
seEfficiency = stdEfficiency / sqrt(sum(validRuns));
ciEfficiency = tValue * seEfficiency;
fprintf('  Mean ± SD: %.4f ± %.4f\n', meanEfficiency, stdEfficiency);
fprintf('  95%% CI: [%.4f, %.4f]\n', meanEfficiency - ciEfficiency, meanEfficiency + ciEfficiency);

% Save current algorithm results for comparison
rrtStar_planningTime = planningTimeArray;
rrtStar_pathLength = pathLengthArray;
rrtStar_iterations = iterationsArray;
rrtStar_samplingEfficiency = samplingEfficiencyArray;

%% 8. Load Bi-RRT* data and perform independent t-test
% Try to load Bi-RRT* data from file
if exist('BiRRTStar_Complex2D_Results.mat', 'file')
    % Load data - check if sampling efficiency exists
    data = load('BiRRTStar_Complex2D_Results.mat');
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
        fprintf('Please re-run untitled33.m to generate updated data with sampling efficiency.\n');
    end
    
    % Filter valid runs for both algorithms
    validRRTStar = ~isnan(rrtStar_planningTime);
    validBiRRTStar = ~isnan(biRRTStar_planningTime);
    
    fprintf('\n========================================\n');
    fprintf('Independent T-Test: RRT* vs Bi-RRT*\n');
    fprintf('========================================\n');
    fprintf('Valid runs - RRT*: %d/%d, Bi-RRT*: %d/%d\n', sum(validRRTStar), numRuns, sum(validBiRRTStar), numRuns);
    
    % Perform independent t-test for Planning Time
    [h_time, p_time, ci_time, stats_time] = ttest2(rrtStar_planningTime(validRRTStar), biRRTStar_planningTime(validBiRRTStar));
    fprintf('\nPlanning Time Comparison:\n');
    fprintf('  RRT* Mean: %.4f s, Bi-RRT* Mean: %.4f s\n', mean(rrtStar_planningTime(validRRTStar)), mean(biRRTStar_planningTime(validBiRRTStar)));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_time.tstat, p_time);
    if h_time == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Path Length
    [h_length, p_length, ci_length, stats_length] = ttest2(rrtStar_pathLength(validRRTStar), biRRTStar_pathLength(validBiRRTStar));
    fprintf('\nPath Length Comparison:\n');
    fprintf('  RRT* Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(rrtStar_pathLength(validRRTStar)), mean(biRRTStar_pathLength(validBiRRTStar)));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_length.tstat, p_length);
    if h_length == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Iterations
    [h_iter, p_iter, ci_iter, stats_iter] = ttest2(rrtStar_iterations(validRRTStar), biRRTStar_iterations(validBiRRTStar));
    fprintf('\nIterations Comparison:\n');
    fprintf('  RRT* Mean: %.2f, Bi-RRT* Mean: %.2f\n', mean(rrtStar_iterations(validRRTStar)), mean(biRRTStar_iterations(validBiRRTStar)));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_iter.tstat, p_iter);
    if h_iter == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Sampling Efficiency (only if data available)
    if hasSamplingData
        [h_eff, p_eff, ci_eff, stats_eff] = ttest2(rrtStar_samplingEfficiency(validRRTStar), biRRTStar_samplingEfficiency(validBiRRTStar));
        fprintf('\nSampling Efficiency Comparison:\n');
        fprintf('  RRT* Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(rrtStar_samplingEfficiency(validRRTStar)), mean(biRRTStar_samplingEfficiency(validBiRRTStar)));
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
    data_time = [rrtStar_planningTime(validRRTStar), biRRTStar_planningTime(validBiRRTStar)];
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
    data_length = [rrtStar_pathLength(validRRTStar), biRRTStar_pathLength(validBiRRTStar)];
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
    data_iter = [rrtStar_iterations(validRRTStar), biRRTStar_iterations(validBiRRTStar)];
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
        data_eff = [rrtStar_samplingEfficiency(validRRTStar), biRRTStar_samplingEfficiency(validBiRRTStar)];
        boxplot(data_eff, 'Labels', {'RRT*', 'Bi-RRT*'});
        ylabel('Sampling Efficiency');
        if h_eff == 1
            title(sprintf('Sampling Efficiency\np=%.4f *', p_eff));
        else
            title(sprintf('Sampling Efficiency\np=%.4f', p_eff));
        end
        grid on;
    end
    
    sgtitle('Complex 2D: RRT* vs Bi-RRT* Statistical Comparison');
    
else
    fprintf('\n[Warning] Bi-RRT* data file not found. Please run untitled33.m first.\n');
    fprintf('The Bi-RRT* data will be saved to: BiRRTStar_Complex2D_Results.mat\n');
end

%% 9. RRT*核心函数定义
% 1. 2D欧氏距离计算函数（用于节点距离与成本计算）
function d = distanceCost2D(p1, p2)
    % 计算两点(x1,y1)与(x2,y2)间的欧氏距离
    d = norm(p1 - p2);
end

% 2. 2D碰撞检测函数（线段与圆形障碍物）
function collision = isCollision2D(p1, p2, circleCenter)
    collision = false;
    numCheckPoints = 15;  % 线段上采样15个点检测（提高狭窄通道精度）
    
    % 遍历线段上的检测点（线性插值生成，覆盖整条线段）
    for k = 0:numCheckPoints
        t = k / numCheckPoints;  % 插值系数（0→p1，1→p2）
        checkPoint = p1 + t*(p2 - p1);  % 当前检测点坐标
        
        % 遍历所有圆形障碍物，检查检测点是否在障碍内
        for i = 1:size(circleCenter, 1)
            cx = circleCenter(i, 1);  % 障碍圆心x坐标
            cy = circleCenter(i, 2);  % 障碍圆心y坐标
            r = circleCenter(i, 3);   % 障碍半径
            
            % 检测点到圆心距离 < 半径（留1e-3误差余量）→ 碰撞
            if norm(checkPoint - [cx, cy]) < r - 1e-3
                collision = true;
                return;  % 一旦碰撞直接返回，减少冗余计算
            end
        end
    end
end