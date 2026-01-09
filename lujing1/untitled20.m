clc; clear; close all; warning off;

%% 1. 障碍物定义与绘制
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物（保留axis equal确保坐标轴完整）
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
display = false;  % 实时显示开关（关闭以加速运行）
searchSize = [200,200,200];  % 搜索空间范围
gamma = 1.5;  % RRT*搜索半径系数
d = 3;  % 空间维度

%% 2.5 统计运行配置
numRuns = 30;  % 运行次数

%% 2.6 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % 初始化单棵树与采样统计（单向RRT*仅需起点树）
    % 树结构：[x, y, z, parent索引, 累积成本]
    RRTree = [source, -1, 0];  % 仅保留起点树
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

%% 4. 单向RRT*主循环（仅从起点扩展单棵树）
    tic;
while iter < maxIter && ~pathFound
    iter = iter + 1;
    
    % 扩展单棵树（仅从起点树扩展）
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
    
    % 检查是否到达目标区域（单向RRT*直接检查与目标的距离）
    if ~isempty(newNode) && norm(newNode(1:3) - goal) < threshold
        pathFound = true;
        % 将目标点添加到树中，便于路径提取
        goalCost = newNode(5) + norm(newNode(1:3) - goal);
        RRTree = [RRTree; goal, size(RRTree,1), goalCost];
        goalIdx = size(RRTree,1);
        break;
    end
    
    if display, pause(0.01); end
end
planningTime = toc;

%% 5. 路径提取（仅保留原始路径，无优化）
    if ~pathFound
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end

    % 提取原始路径（从目标点回溯到起点，无剪裁、无平滑）
    rawPath = [];
    current = goalIdx;  % 从目标点开始回溯
    while current ~= -1
        rawPath = [RRTree(current,1:3); rawPath];
        current = RRTree(current,4);
    end
    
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
fprintf('\n========== 统计分析结果 (单向RRT* 无优化) ==========\n');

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

% 保存数据供显著性检验使用（单向RRT*系列对比）
save('results_unirrt_noopt.mat', 'validPlanningTimes', 'validPathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他单向RRT*方法对比
fprintf('\n========== 显著性检验 (单向RRT*系列) ==========\n');
fprintf('本方法：无优化\n\n');

% 检查其他方法的数据
file_greedy = exist('results_unirrt_greedy.mat', 'file');
file_spline = exist('results_unirrt_spline.mat', 'file');
file_fusion = exist('results_unirrt_fusion.mat', 'file');

if file_greedy || file_spline || file_fusion
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (无优化):   均值=%.2f\n', meanPathLength);
    
    if file_greedy
        data_greedy = load('results_unirrt_greedy.mat');
        [~, p_greedy] = ttest(validPathLengths, data_greedy.validClippedPathLengths);
        delta = mean(validPathLengths) - mean(data_greedy.validClippedPathLengths);
        pct = delta / mean(validPathLengths) * 100;
        fprintf('  vs 贪心剪裁:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_greedy.validClippedPathLengths), delta, pct, p_greedy, getSignificanceLabel(p_greedy));
    end
    
    if file_spline
        data_spline = load('results_unirrt_spline.mat');
        [~, p_spline] = ttest(validPathLengths, data_spline.validSplinePathLengths);
        delta = mean(validPathLengths) - mean(data_spline.validSplinePathLengths);
        pct = delta / mean(validPathLengths) * 100;
        fprintf('  vs 改进样条:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_spline.validSplinePathLengths), delta, pct, p_spline, getSignificanceLabel(p_spline));
    end
    
    if file_fusion
        data_fusion = load('results_unirrt_fusion.mat');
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

%% 6. 最终可视化（仅显示原始路径，删除文字/数字）
figure(2);
% 重绘障碍物（保持axis equal确保坐标轴比例正确）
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

% 绘制核心元素（仅图形，无文字标注）
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'r-', 'LineWidth', 2);

% 保留英文标题（删除legend和text，无图片内文字）
title('RRT* Path Planning Result (No Optimization)');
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

sgtitle(sprintf('单向RRT* 无优化算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');
%% 8. 核心函数1：RRT*扩展函数（单树扩展逻辑）
function [tree, newNode, samples] = rrtStarExtend(tree, goal, stepsize, gamma, d, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    n = size(tree,1);
    newNode = [];
    samples = struct('total', 1, 'valid', 0, 'point', []);
    
    % 采样策略（10%目标偏向，单向RRT*仅偏向目标点）
    if rand < 0.1
        sample = goal;  % 偏向目标采样
    else
        sample = [rand*searchSize(1), rand*searchSize(2), rand*searchSize(3)];  % 随机采样
    end
    samples.point = sample;
    
    % 最近节点搜索
    [~, nearestIdx] = min(pdist2(tree(:,1:3), sample));
    nearestNode = tree(nearestIdx,1:3);
    
    % 新节点生成（限制步长，避免过远扩展）
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < eps, return; end  % 方向向量无效时返回空
    newPoint = nearestNode + (dir/dist)*min(stepsize, dist);
    
    % 碰撞检测（新节点与父节点连线碰撞则丢弃）
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;
    end
    
    % 最优父节点选择（RRT*核心特性，找成本最低的父节点）
    radius = min(gamma*(log(n)/n)^(1/d), stepsize*2);  % 自适应搜索半径
    candidateIdxs = find(pdist2(tree(:,1:3), newPoint) < radius);
    minCost = tree(nearestIdx,5) + distanceCost3(nearestNode, newPoint);
    bestParentIdx = nearestIdx;
    
    % 遍历候选节点，更新最优父节点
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
    
    % 添加新节点到树中，标记为有效采样
    newNode = [newPoint, bestParentIdx, minCost];
    tree = [tree; newNode];
    samples.valid = 1;
    
    % Rewire优化（更新候选节点的父节点，降低整体路径成本）
    for idx = candidateIdxs'
        if idx == bestParentIdx, continue; end  % 跳过自身父节点
        candidateNode = tree(idx,1:3);
        if ~isCollision(newPoint, candidateNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            newCost = newNode(5) + distanceCost3(newPoint, candidateNode);
            if newCost < tree(idx,5)  % 新路径成本更低则更新
                tree(idx,4) = size(tree,1);  % 更新父节点索引
                tree(idx,5) = newCost;       % 更新累积成本
            end
        end
    end
end
%% 9. 核心函数2：碰撞检测函数（球体+圆柱体障碍物）
function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    numCheck = 15;  % 线段分段检测（避免漏检，均匀采样15个点）
    for k = 0:numCheck
        % 生成线段上的检测点（从p1到p2均匀分布）
        checkPoint = p1 + k/numCheck*(p2-p1);
        
        % 1. 球体障碍物碰撞检测（距离小于半径则碰撞）
        for i = 1:size(circleCenter,1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 1e-3  % 预留浮点误差
                collision = true;
                return;
            end
        end
        
        % 2. 圆柱体障碍物碰撞检测（XY平面距离+Z轴高度双重判断）
        for i = 1:size(cylinderMatrix,1)
            cylCenterXY = cylinderMatrix(i,:);
            cylRadius = cylinderRMatrix(i);
            cylHeight = cylinderHMatrix(i);
            % XY平面：检测点到圆柱中心距离；Z轴：检测点是否在圆柱高度范围内
            if checkPoint(3) >= 0 && checkPoint(3) <= cylHeight && ...
               norm(checkPoint(1:2)-cylCenterXY) < cylRadius - 1e-3
                collision = true;
                return;
            end
        end
    end
end

%% 10. 辅助函数：欧氏距离计算（路径成本基础）
function d = distanceCost3(p1, p2)
    d = norm(p1 - p2);  % 3D空间中欧氏距离，用于计算路径段成本
end

%% 11. 辅助函数：计算路径总长度
function length = calculatePathLength(path)
    if size(path, 1) < 2
        length = 0;
        return;
    end
    length = sum(sqrt(sum(diff(path, [], 1).^2, 2)));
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