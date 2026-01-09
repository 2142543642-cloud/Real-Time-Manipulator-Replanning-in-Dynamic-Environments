clc; clear; close all; warning off;

%% 1. 障碍物定义与绘制
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物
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

%% 2. 参数设置
source = [10,10,10];  % 起点
goal = [150,150,150];  % 终点
stepsize = 10;  % 扩展步长
threshold = 10;  % 树连接阈值
maxIter = 20000;  % 最大迭代次数
display = false;  % 实时显示开关（关闭以加快运行）
searchSize = [200,200,200];  % 搜索空间范围
gamma = 1.5;  % RRT*搜索半径系数
d = 3;  % 空间维度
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
    
    % 初始化双向树与采样统计
    % 树结构：[x, y, z, parent索引, 累积成本]
    RRTree1 = [source, -1, 0];  % 起点树
    RRTree2 = [goal, -1, 0];    % 终点树
    iter = 0;
    pathFound = [];

    % 采样统计变量（仅记录采样点，不显示数值）
    totalSamples = 0;       
    validSamples = 0;       
    sampleHistory = [];     

    % 绘制起点和终点（无文字标注）- 仅第一次运行
    if runIdx == 1
        scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
        scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
        hold on;
    end

%% 4. 双向RRT*主循环
tic;
while iter < maxIter && isempty(pathFound)
    iter = iter + 1;
    
    % 扩展第一棵树（起点树）
    [RRTree1, newNode1, samples1] = rrtStarExtend(RRTree1, RRTree2, goal, stepsize, ...
        gamma, d, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % 更新采样统计（仅记录）
    totalSamples = totalSamples + samples1.total;
    validSamples = validSamples + samples1.valid;
    if samples1.total > 0
        sampleHistory = [sampleHistory; samples1.point];
    end
    
    % 可视化树1扩展（无文字）
    if ~isempty(newNode1) && display
        plot3([RRTree1(newNode1(4),1); newNode1(1)], ...
              [RRTree1(newNode1(4),2); newNode1(2)], ...
              [RRTree1(newNode1(4),3); newNode1(3)], 'b-', 'LineWidth', 1);
    end
    
    % 检查连接
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    % 扩展第二棵树（终点树）
    [RRTree2, newNode2, samples2] = rrtStarExtend(RRTree2, RRTree1, source, stepsize, ...
        gamma, d, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % 更新采样统计（仅记录）
    totalSamples = totalSamples + samples2.total;
    validSamples = validSamples + samples2.valid;
    if samples2.total > 0
        sampleHistory = [sampleHistory; samples2.point];
    end
    
    % 可视化树2扩展（无文字）
    if ~isempty(newNode2) && display
        plot3([RRTree2(newNode2(4),1); newNode2(1)], ...
              [RRTree2(newNode2(4),2); newNode2(2)], ...
              [RRTree2(newNode2(4),3); newNode2(3)], 'r-', 'LineWidth', 1);
    end
    
    % 检查连接
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. 路径提取与优化
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        clippedPathLengths(runIdx) = NaN;
        splinePathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % 提取原始路径
    path1 = [];
    current = pathFound(1);  % 树1相遇节点
    while current ~= -1
        path1 = [RRTree1(current,1:3); path1];
        current = RRTree1(current,4);
    end

    path2 = [];
    current = pathFound(2);  % 树2相遇节点
    while current ~= -1
        path2 = [path2; RRTree2(current,1:3)];
        current = RRTree2(current,4);
    end
    rawPath = [path1; path2(2:end,:)];  % 合并路径（去重）

    % 贪心算法剪裁路径
    clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix);

    % 三次样条插值平滑路径
    splinePath = cubicSplineInterpolation(clippedPath, 20);  % 20个插值点/段

    % 验证平滑路径无碰撞（碰撞则回退）
    if ~checkFullPathCollision(splinePath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        splinePath = clippedPath;  % 移除warning文字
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
fprintf('\n========== 统计分析结果 (RRT* + 贪心剪裁 + 样条) ==========\n');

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

% 保存本方法的数据（用于显著性检验）
save('results_rrtstar_fusion.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validClippedPathLengths', 'validSplinePathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他RRT*方法对比
fprintf('\n========== 显著性检验 (RRT*系列) ==========\n');
fprintf('本方法：贪心+样条融合\n\n');

% 检查其他方法的数据
file_noopt = exist('results_rrtstar_noopt.mat', 'file');
file_greedy = exist('results_rrtstar_greedy.mat', 'file');
file_spline = exist('results_rrtstar_spline.mat', 'file');

if file_noopt || file_greedy || file_spline
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (融合):     均值=%.2f\n', meanSplinePathLength);
    
    if file_noopt
        data_noopt = load('results_rrtstar_noopt.mat');
        [~, p_noopt] = ttest(validSplinePathLengths, data_noopt.validPathLengths);
        delta = mean(validSplinePathLengths) - mean(data_noopt.validPathLengths);
        pct = -delta / mean(data_noopt.validPathLengths) * 100;
        fprintf('  vs 无优化:       均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_noopt.validPathLengths), delta, pct, p_noopt, getSignificanceLabel(p_noopt));
    end
    
    if file_greedy
        data_greedy = load('results_rrtstar_greedy.mat');
        [~, p_greedy] = ttest(validSplinePathLengths, data_greedy.validClippedPathLengths);
        delta = mean(validSplinePathLengths) - mean(data_greedy.validClippedPathLengths);
        pct = delta / mean(validSplinePathLengths) * 100;
        fprintf('  vs 贪心剪裁:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_greedy.validClippedPathLengths), delta, pct, p_greedy, getSignificanceLabel(p_greedy));
    end
    
    if file_spline
        data_spline = load('results_rrtstar_spline.mat');
        [~, p_spline] = ttest(validSplinePathLengths, data_spline.validSplinePathLengths);
        delta = mean(validSplinePathLengths) - mean(data_spline.validSplinePathLengths);
        pct = -delta / mean(data_spline.validSplinePathLengths) * 100;
        fprintf('  vs 样条平滑:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_spline.validSplinePathLengths), delta, pct, p_spline, getSignificanceLabel(p_spline));
    end
    
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3 n4 n5;

%% 6. 最终可视化（标题改为英文）
figure(2);
% 重绘障碍物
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

% 绘制核心图形元素（无文字标注）
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k--', 'LineWidth', 1.5);  % 原始路径
plot3(finalClippedPath(:,1), finalClippedPath(:,2), finalClippedPath(:,3), 'b-', 'LineWidth', 1.5);  % 剪裁路径
plot3(finalSplinePath(:,1), finalSplinePath(:,2), finalSplinePath(:,3), 'r-', 'LineWidth', 2);  % 平滑路径

% 标题改为英文（核心修改点）
title('Bidirectional RRT* Path Optimization Result (Greedy Pruning + Cubic Spline)');

% 优化图像显示（无文字干扰）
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

sgtitle(sprintf('RRT* + 贪心剪裁 + 样条算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. 核心函数定义（保留功能，移除无关文字）
function [tree, newNode, samples] = rrtStarExtend(tree, otherTree, target, stepsize, gamma, d, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    n = size(tree,1);
    newNode = [];
    samples = struct('total', 1, 'valid', 0, 'point', []);
    
    % 采样策略（10%目标偏向）
    if rand < 0.1
        sample = target;
    else
        sample = [rand*searchSize(1), rand*searchSize(2), rand*searchSize(3)];
    end
    samples.point = sample;
    
    % 最近节点搜索
    [~, nearestIdx] = min(pdist2(tree(:,1:3), sample));
    nearestNode = tree(nearestIdx,1:3);
    
    % 新节点生成
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < eps, return; end
    newPoint = nearestNode + (dir/dist)*min(stepsize, dist);
    
    % 碰撞检测
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;
    end
    
    % 最优父节点选择
    radius = min(gamma*(log(n)/n)^(1/d), stepsize*2);
    candidateIdxs = find(pdist2(tree(:,1:3), newPoint) < radius);
    minCost = tree(nearestIdx,5) + distanceCost3(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    
    for idx = candidateIdxs'
        candidateNode = tree(idx,1:3);
        if ~isCollision(candidateNode, newPoint, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            candidateCost = tree(idx,5) + distanceCost3(candidateNode, newPoint);
            if candidateCost < minCost
                minCost = candidateCost;
                bestParentIdx = idx;
            end
        end
    end
    
    % 添加新节点
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    samples.valid = 1;
    
    % Rewire优化
    for idx = candidateIdxs'
        if idx == bestParentIdx, continue; end
        candidateNode = tree(idx,1:3);
        if ~isCollision(newPoint, candidateNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            newCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCost < tree(idx,5)
                tree(idx,4) = size(tree,1);
                tree(idx,5) = newCost;
            end
        end
    end
end

function clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    clippedPath = rawPath(1,:);
    currentIdx = 1;
    n = size(rawPath,1);
    
    while currentIdx < n
        % 尝试最大跳跃
        for i = n:-1:currentIdx+1
            if ~isCollision(rawPath(currentIdx,:), rawPath(i,:), circleCenter, r, ...
                    cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
                clippedPath = [clippedPath; rawPath(i,:)];
                currentIdx = i;
                break;
            end
        end
        % 无法跳跃则顺序前进
        if currentIdx == size(clippedPath,1)
            currentIdx = currentIdx + 1;
            if currentIdx <= n
                clippedPath = [clippedPath; rawPath(currentIdx,:)];
            else
                break;
            end
        end
    end
end

function splinePath = cubicSplineInterpolation(controlPoints, numPointsPerSeg)
    n = size(controlPoints,1);
    if n <= 2
        splinePath = controlPoints;
        return;
    end
    dim = size(controlPoints,2);
    splinePath = [];
    
    % 对每个维度单独插值
    for dimIdx = 1:dim
        y = controlPoints(:, dimIdx);
        
        % 计算参数t
        t = zeros(n,1);
        for i = 2:n
            t(i) = t(i-1) + norm(controlPoints(i,:) - controlPoints(i-1,:));
        end
        t = t / t(end);
        
        % 求解二阶导数
        h = diff(t);
        b = zeros(n,1);
        for i = 2:n-1
            b(i) = 6 * ((y(i+1) - y(i))/h(i) - (y(i) - y(i-1))/h(i-1));
        end
        
        % 构建三对角矩阵
        A = zeros(n);
        A(1,1) = 1; A(n,n) = 1;
        for i = 2:n-1
            A(i,i-1) = h(i-1);
            A(i,i) = 2*(h(i-1) + h(i));
            A(i,i+1) = h(i);
        end
        
        M = A \ b;
        
        % 生成插值点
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
    
    % 去重
    splinePath = unique(splinePath, 'rows');
end

function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    numCheck = 15;
    for k = 0:numCheck
        checkPoint = p1 + k/numCheck*(p2-p1);
        
        % 球体碰撞检测
        for i = 1:size(circleCenter,1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 1e-3
                collision = true;
                return;
            end
        end
        
        % 圆柱体碰撞检测
        for i = 1:size(cylinderMatrix,1)
            cylCenterXY = cylinderMatrix(i,:);
            cylRadius = cylinderRMatrix(i);
            cylHeight = cylinderHMatrix(i);
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight
                if norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3
                    collision = true;
                    return;
                end
            end
        end
    end
end

function valid = checkFullPathCollision(path, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    valid = true;
    for i = 1:size(path,1)-1
        if isCollision(path(i,:), path(i+1,:), circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            valid = false;
            return;
        end
    end
end

function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);
end

function pathFound = checkConnection(tree1, tree2, threshold)
    pathFound = [];
    distMatrix = pdist2(tree1(:,1:3), tree2(:,1:3));
    [minDist, idx] = min(distMatrix(:));
    if minDist < threshold
        [i,j] = ind2sub(size(distMatrix), idx);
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