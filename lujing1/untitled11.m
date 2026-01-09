clc; clear; close all; warning off;

%% 1. 障碍物定义与绘制
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物（保留坐标轴，标题改为英文）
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
% 关键1：保留完整坐标轴（含标签），标题改为英文
xlabel('X'); ylabel('Y'); zlabel('Z');  % 保留坐标轴标签（无数字冗余）
title('Bi-RRT* Tree Expansion Process');  % 英文标题：双向RRT*树扩展过程
grid on;  % 可选：保留网格，增强坐标轴可读性

%% 2. 参数设置（无修改，仅计算逻辑）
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

    % 采样统计变量（仅用于计算，不显示）
    totalSamples = 0;       % 总采样点数
    validSamples = 0;       % 有效采样点数
    sampleHistory = [];     % 采样点历史

    % 绘制起点和终点（无文字标注，仅保留图形）- 仅第一次运行
    if runIdx == 1
        scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
        scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
        hold on;
    end

%% 4. 双向RRT*主循环（无优化模块，无修改）
tic;
while iter < maxIter && isempty(pathFound)
    iter = iter + 1;
    
    % 扩展第一棵树（起点树）
    [RRTree1, newNode1, samples1] = rrtStarExtend(RRTree1, RRTree2, goal, stepsize, ...
        gamma, d, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    
    % 更新采样统计（仅计算，不显示）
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
    
    % 更新采样统计（仅计算，不显示）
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

%% 5. 路径提取（仅保留原始路径，无优化，无修改）
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % 提取原始路径（无剪裁、无平滑）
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

    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 (RRT* 无优化) ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值和标准差
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间
alpha_level = 0.05;
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validSamplingEfficiency);

ci95_planningTime = tinv(1-alpha_level/2, max(n1-1,1)) * stdPlanningTime / sqrt(n1);
ci95_pathLength = tinv(1-alpha_level/2, max(n2-1,1)) * stdPathLength / sqrt(n2);
ci95_samplingEfficiency = tinv(1-alpha_level/2, max(n3-1,1)) * stdSamplingEfficiency / sqrt(n3);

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

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用（RRT*系列对比）
save('results_rrtstar_noopt.mat', 'validPlanningTimes', 'validPathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他RRT*方法对比
fprintf('\n========== 显著性检验 (RRT*系列) ==========\n');
fprintf('本方法：无优化\n\n');

% 检查其他方法的数据
file_greedy = exist('results_rrtstar_greedy.mat', 'file');
file_spline = exist('results_rrtstar_spline.mat', 'file');
file_fusion = exist('results_rrtstar_fusion.mat', 'file');

if file_greedy || file_spline || file_fusion
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (无优化):   均值=%.2f\n', meanPathLength);
    
    if file_greedy
        data_greedy = load('results_rrtstar_greedy.mat');
        [~, p_greedy] = ttest(validPathLengths, data_greedy.validClippedPathLengths);
        delta = mean(validPathLengths) - mean(data_greedy.validClippedPathLengths);
        pct = delta / mean(validPathLengths) * 100;
        fprintf('  vs 贪心剪裁:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_greedy.validClippedPathLengths), delta, pct, p_greedy, getSignificanceLabel(p_greedy));
    end
    
    if file_spline
        data_spline = load('results_rrtstar_spline.mat');
        [~, p_spline] = ttest(validPathLengths, data_spline.validSplinePathLengths);
        delta = mean(validPathLengths) - mean(data_spline.validSplinePathLengths);
        pct = delta / mean(validPathLengths) * 100;
        fprintf('  vs 样条平滑:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_spline.validSplinePathLengths), delta, pct, p_spline, getSignificanceLabel(p_spline));
    end
    
    if file_fusion
        data_fusion = load('results_rrtstar_fusion.mat');
        [~, p_fusion] = ttest(validPathLengths, data_fusion.validSplinePathLengths);
        delta = mean(validPathLengths) - mean(data_fusion.validSplinePathLengths);
        pct = delta / mean(validPathLengths) * 100;
        fprintf('  vs 贪心+样条:    均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_fusion.validSplinePathLengths), delta, pct, p_fusion, getSignificanceLabel(p_fusion));
    end
    
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3;

%% 6. 最终可视化（删除数字/冗余文字，保留坐标轴+英文标题）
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

% 绘制采样点和原始路径（无文字标注）
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k-', 'LineWidth', 1.5);  % 仅显示原始路径

% 关键2：保留完整坐标轴+英文标题，删除数字/冗余文字
xlabel('X'); ylabel('Y'); zlabel('Z');  % 保留坐标轴标签
title('Bi-RRT* Path Planning Result (No Optimization)');  % 英文标题：双向RRT*路径规划结果（无优化）
grid on;  % 可选：保留网格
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

sgtitle(sprintf('RRT* 无优化算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. 核心函数定义（保留基础功能，无修改）

% RRT*扩展函数（含采样统计）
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
    if dist < eps, return; end  % 方向向量无效
    newPoint = nearestNode + (dir/dist)*min(stepsize, dist);  % 限制步长
    
    % 碰撞检测
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;
    end
    
    % 最优父节点选择
    radius = min(gamma*(log(n)/n)^(1/d), stepsize*2);  % 自适应搜索半径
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
    
    % Rewire优化（算法原生优化，保留）
    for idx = candidateIdxs'
        if idx == bestParentIdx, continue; end
        candidateNode = tree(idx,1:3);
        if ~isCollision(newPoint, candidateNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            newCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCost < tree(idx,5)
                tree(idx,4) = size(tree,1);  % 更新父节点
                tree(idx,5) = newCost;
            end
        end
    end
end

% 碰撞检测函数
function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    numCheck = 15;  % 线段碰撞检查点数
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
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight  % 高度范围内
                if norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3  % 径向碰撞
                    collision = true;
                    return;
                end
            end
        end
    end
end

% 距离计算
function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);
end

% 树连接检查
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