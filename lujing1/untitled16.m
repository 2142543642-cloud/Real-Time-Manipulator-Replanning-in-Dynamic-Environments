clc; clear; close all; warning off;

%% 1. 障碍物定义与绘制
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物（保留坐标轴完整，axis equal保证比例一致）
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
threshold = 10;  % 目标连接阈值
maxIter = 20000;  % 最大迭代次数
display = false;  % 实时显示开关（关闭以加快运行）
searchSize = [200,200,200];  % 搜索空间范围
gamma = 1.5;  % RRT*搜索半径系数
d = 3;  % 空间维度
numRuns = 30;  % 运行次数用于统计分析

%% 2.5 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
clippedPathLengths = zeros(numRuns, 1);  % 贪心剪裁后的长度
splinePathLengths = zeros(numRuns, 1);   % 样条平滑后的最终长度
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % 初始化单棵树与采样统计
    % 树结构：[x, y, z, parent索引, 累积成本]
    RRTree = [source, -1, 0];  % 起点树
    iter = 0;
    pathFound = false;
    goalIdx = -1;  % 目标点在树中的索引

    % 采样统计变量
    totalSamples = 0;       % 总采样点数
    validSamples = 0;       % 有效采样点数
    sampleHistory = [];     % 采样点历史

    % 绘制起点和终点（仅图标，无文字标注）- 仅第一次运行
    if runIdx == 1
        scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
        scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
        hold on;
    end

%% 4. 单向RRT*主循环
tic;
while iter < maxIter && ~pathFound
    iter = iter + 1;
    
    % 扩展单棵树
    [RRTree, newNode, samples] = rrtStarExtend(RRTree, goal, stepsize, ...
        gamma, d, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % 更新采样统计
    totalSamples = totalSamples + samples.total;
    validSamples = validSamples + samples.valid;
    if samples.total > 0
        sampleHistory = [sampleHistory; samples.point];
    end
    
    % 可视化树扩展（仅线条，无文字）
    if ~isempty(newNode) && display
        plot3([RRTree(newNode(4),1); newNode(1)], ...
              [RRTree(newNode(4),2); newNode(2)], ...
              [RRTree(newNode(4),3); newNode(3)], 'b-', 'LineWidth', 1);
    end
    
    % 检查是否到达目标区域
    if ~isempty(newNode) && norm(newNode(1:3) - goal) < threshold
        pathFound = true;
        % 将目标点添加到树中
        goalCost = newNode(5) + norm(newNode(1:3) - goal);
        RRTree = [RRTree; goal, size(RRTree,1), goalCost];
        goalIdx = size(RRTree,1);
        break;
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. 路径提取与优化
    if ~pathFound
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % 提取原始路径
    rawPath = [];
    current = goalIdx;  % 从目标点回溯
    while current ~= -1
        rawPath = [RRTree(current,1:3); rawPath];
        current = RRTree(current,4);
    end

    % 贪心算法剪裁路径
    clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix);

    % 三次样条插值平滑路径
    splinePath = cubicSplineInterpolation(clippedPath, 20);  % 20个插值点/段

    % 验证平滑路径无碰撞
    if ~checkFullPathCollision(splinePath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        splinePath = clippedPath;  % 碰撞时回退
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
fprintf('\n========== 统计分析结果 (单向RRT* + 贪心+样条) ==========\n');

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

fprintf('\n剪裁路径长度 (贪心优化后):\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanClippedPathLength, ci95_clippedPathLength, ...
    meanClippedPathLength - ci95_clippedPathLength, meanClippedPathLength + ci95_clippedPathLength);

fprintf('\n样条平滑路径长度 (最终路径):\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanSplinePathLength, ci95_splinePathLength, ...
    meanSplinePathLength - ci95_splinePathLength, meanSplinePathLength + ci95_splinePathLength);

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用
save('results_unirrt_fusion.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validClippedPathLengths', 'validSplinePathLengths', 'validSamplingEfficiency');

fprintf('\n========== 显著性检验 (单向RRT*系列) ==========\n');
fprintf('本方法：贪心+样条融合\n\n');
if exist('results_unirrt_noopt.mat','file') || exist('results_unirrt_greedy.mat','file') || exist('results_unirrt_spline.mat','file')
    fprintf('【最终路径长度对比】\n本方法 (融合): 均值=%.2f\n', meanSplinePathLength);
    if exist('results_unirrt_noopt.mat','file')
        d=load('results_unirrt_noopt.mat'); [~,p]=ttest(validSplinePathLengths,d.validPathLengths);
        delta=mean(validSplinePathLengths)-mean(d.validPathLengths); pct=-delta/mean(d.validPathLengths)*100;
        fprintf('  vs 无优化: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validPathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    if exist('results_unirrt_greedy.mat','file')
        d=load('results_unirrt_greedy.mat'); [~,p]=ttest(validSplinePathLengths,d.validClippedPathLengths);
        delta=mean(validSplinePathLengths)-mean(d.validClippedPathLengths); pct=delta/mean(validSplinePathLengths)*100;
        fprintf('  vs 贪心剪裁: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validClippedPathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    if exist('results_unirrt_spline.mat','file')
        d=load('results_unirrt_spline.mat'); [~,p]=ttest(validSplinePathLengths,d.validSplinePathLengths);
        delta=mean(validSplinePathLengths)-mean(d.validSplinePathLengths); pct=-delta/mean(d.validSplinePathLengths)*100;
        fprintf('  vs 改进样条: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validSplinePathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3;

%% 6. 最终可视化（删除文字/数字，保留英文标题与完整坐标轴）
figure(2);
% 重绘障碍物（保证坐标轴完整）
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

% 绘制核心元素（无文字标注）
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k--', 'LineWidth', 1.5);  % 原始路径
plot3(finalClippedPath(:,1), finalClippedPath(:,2), finalClippedPath(:,3), 'b-', 'LineWidth', 1.5);  % 剪裁路径
plot3(finalSplinePath(:,1), finalSplinePath(:,2), finalSplinePath(:,3), 'r-', 'LineWidth', 2);  % 平滑路径

% 保留英文标题，删除legend（图例文字）和text（统计数字）
title('RRT* Path Optimization Result (Greedy Clipping + Cubic Spline)');
axis tight;
box on;

%% 7. 统计数据可视化
figure(3);
set(gcf, 'Position', [100, 100, 1200, 600]);

subplot(1, 3, 1);
histogram(validPlanningTimes, 15, 'FaceColor', [0.2, 0.6, 0.8]);
hold on;
xline(meanPlanningTime, 'r-', 'LineWidth', 2);
xline(meanPlanningTime - ci95_planningTime, 'r--', 'LineWidth', 1.5);
xline(meanPlanningTime + ci95_planningTime, 'r--', 'LineWidth', 1.5);
xlabel('规划时间 (秒)'); ylabel('频次');
title(sprintf('规划时间分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPlanningTime, meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime));
grid on;

subplot(1, 3, 2);
histogram(validPathLengths, 15, 'FaceColor', [0.8, 0.4, 0.2]);
hold on;
xline(meanPathLength, 'r-', 'LineWidth', 2);
xline(meanPathLength - ci95_pathLength, 'r--', 'LineWidth', 1.5);
xline(meanPathLength + ci95_pathLength, 'r--', 'LineWidth', 1.5);
xlabel('路径长度'); ylabel('频次');
title(sprintf('原始路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPathLength, meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength));
grid on;

subplot(1, 3, 3);
histogram(validSamplingEfficiency, 15, 'FaceColor', [0.4, 0.8, 0.4]);
hold on;
xline(meanSamplingEfficiency, 'r-', 'LineWidth', 2);
xline(meanSamplingEfficiency - ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xline(meanSamplingEfficiency + ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xlabel('采样效率 (%)'); ylabel('频次');
title(sprintf('采样效率分布\n均值=%.2f%%, 95%%CI=[%.2f%%, %.2f%%]', ...
    meanSamplingEfficiency, meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency));
grid on;

sgtitle(sprintf('单向RRT* 算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. 核心函数定义（保持原逻辑不变）
function [tree, newNode, samples] = rrtStarExtend(tree, goal, stepsize, gamma, d, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    n = size(tree,1);
    newNode = [];
    samples = struct('total', 1, 'valid', 0, 'point', []);
    
    % 采样策略（10%目标偏向）
    if rand < 0.1
        sample = goal;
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
        for i = n:-1:currentIdx+1
            if ~isCollision(rawPath(currentIdx,:), rawPath(i,:), circleCenter, r, ...
                    cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
                clippedPath = [clippedPath; rawPath(i,:)];
                currentIdx = i;
                break;
            end
        end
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
    
    for dimIdx = 1:dim
        y = controlPoints(:, dimIdx);
        t = zeros(n,1);
        for i = 2:n
            t(i) = t(i-1) + norm(controlPoints(i,:) - controlPoints(i-1,:));
        end
        t = t / t(end);
        h = diff(t);
        b = zeros(n,1);
        
        for i = 2:n-1
            b(i) = 6 * ((y(i+1) - y(i))/h(i) - (y(i) - y(i-1))/h(i-1));
        end
        
        A = zeros(n);
        A(1,1) = 1; A(n,n) = 1;
        for i = 2:n-1
            A(i,i-1) = h(i-1);
            A(i,i) = 2*(h(i-1) + h(i));
            A(i,i+1) = h(i);
        end
        
        M = A \ b;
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
    
    splinePath = unique(splinePath, 'rows');
end

function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    numCheck = 15;
    for k = 0:numCheck
        checkPoint = p1 + k/numCheck*(p2-p1);
        
        for i = 1:size(circleCenter,1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 1e-3
                collision = true;
                return;
            end
        end
        
        for i = 1:size(cylinderMatrix,1)
            cylCenterXY = cylinderMatrix(i,:);
            cylRadius = cylinderRMatrix(i);
            cylHeight = cylinderHMatrix(i);
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight && ...
               norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3
                collision = true;
                return;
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