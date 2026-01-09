clc; clear; close all; warning off;

%% 1. 障碍物定义与绘制
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];
r = [50;20;20;15;15];
cylinderMatrix = [10,100;40,40];
cylinderRMatrix = [10;20];
cylinderHMatrix = [200;150];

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
source = [10,10,10];
goal = [150,150,150];
stepsize = 10;
threshold = 10;
maxIter = 20000;
display = false;  % 关闭实时显示以加速运行
searchSize = [200,200,200];
gamma = 50;  % RRT*搜索半径系数
d = 3;  % 空间维度

%% 2.5 统计运行配置
numRuns = 30;

%% 2.6 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
clippedPathLengths = zeros(numRuns, 1);
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % 初始化单棵树
    RRTree = [source, -1, 0];  % [x, y, z, parent索引, 累积成本]
    iter = 0;
    pathFound = false;
    goalIdx = -1;
    
    % 采样统计变量
    totalSamples = 0;
    validSamples = 0;
    sampleHistory = [];
    
    % 绘制起点和终点（仅第一次运行）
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
        [RRTree, newNode, samples] = rrtStarExtend(RRTree, goal, stepsize, gamma, d, ...
            circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
        
        % 更新采样统计
        totalSamples = totalSamples + samples.total;
        validSamples = validSamples + samples.valid;
        if ~isempty(samples.point)
            sampleHistory = [sampleHistory; samples.point];
        end
        
        % 可视化树扩展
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

    %% 5. 路径提取与贪心剪裁
    if ~pathFound
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        clippedPathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end
    
    % 提取原始路径
    rawPath = [];
    current = goalIdx;
    while current ~= -1
        rawPath = [RRTree(current,1:3); rawPath];
        current = RRTree(current,4);
    end
    
    % 贪心路径剪裁
    clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix);
    
    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    clippedPathLengths(runIdx) = calculatePathLength(clippedPath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalClippedPath = clippedPath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 (单向RRT* + 贪心剪裁) ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validClippedPathLengths = clippedPathLengths(~isnan(clippedPathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值和标准差
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanClippedPathLength = mean(validClippedPathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdClippedPathLength = std(validClippedPathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间
alpha_level = 0.05;
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validClippedPathLengths);
n4 = length(validSamplingEfficiency);

ci95_planningTime = tinv(1-alpha_level/2, max(n1-1,1)) * stdPlanningTime / sqrt(n1);
ci95_pathLength = tinv(1-alpha_level/2, max(n2-1,1)) * stdPathLength / sqrt(n2);
ci95_clippedPathLength = tinv(1-alpha_level/2, max(n3-1,1)) * stdClippedPathLength / sqrt(n3);
ci95_samplingEfficiency = tinv(1-alpha_level/2, max(n4-1,1)) * stdSamplingEfficiency / sqrt(n4);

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

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用
save('results_unirrt_greedy.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validClippedPathLengths', 'validSamplingEfficiency');

fprintf('\n========== 显著性检验 (单向RRT*系列) ==========\n');
fprintf('本方法：贪心剪裁\n\n');
if exist('results_unirrt_noopt.mat','file') || exist('results_unirrt_spline.mat','file') || exist('results_unirrt_fusion.mat','file')
    fprintf('【最终路径长度对比】\n本方法 (贪心): 均值=%.2f\n', meanClippedPathLength);
    if exist('results_unirrt_noopt.mat','file')
        d=load('results_unirrt_noopt.mat'); [~,p]=ttest(validClippedPathLengths,d.validPathLengths);
        delta=mean(validClippedPathLengths)-mean(d.validPathLengths); pct=-delta/mean(d.validPathLengths)*100;
        fprintf('  vs 无优化: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validPathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    if exist('results_unirrt_spline.mat','file')
        d=load('results_unirrt_spline.mat'); [~,p]=ttest(validClippedPathLengths,d.validSplinePathLengths);
        delta=mean(validClippedPathLengths)-mean(d.validSplinePathLengths); pct=delta/mean(validClippedPathLengths)*100;
        fprintf('  vs 改进样条: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validSplinePathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    if exist('results_unirrt_fusion.mat','file')
        d=load('results_unirrt_fusion.mat'); [~,p]=ttest(validClippedPathLengths,d.validSplinePathLengths);
        delta=mean(validClippedPathLengths)-mean(d.validSplinePathLengths); pct=delta/mean(validClippedPathLengths)*100;
        fprintf('  vs 贪心+样条: 均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n',mean(d.validSplinePathLengths),delta,pct,p,getSignificanceLabel(p));
    end
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3 n4;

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
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k--', 'LineWidth', 1.5);
plot3(finalClippedPath(:,1), finalClippedPath(:,2), finalClippedPath(:,3), 'r-', 'LineWidth', 2);

% 保留英文标题，删除legend（图例文字）和text（统计数字）
title('RRT* Path Optimization Result (Greedy Clipping Only)');
axis tight;
box on;

%% 6.5. 统计数据可视化
figure(3);
set(gcf, 'Position', [100, 100, 1200, 800]);

subplot(2, 2, 1);
histogram(validPlanningTimes, 15, 'FaceColor', [0.2, 0.6, 0.8]);
hold on;
xline(meanPlanningTime, 'r-', 'LineWidth', 2);
xline(meanPlanningTime - ci95_planningTime, 'r--', 'LineWidth', 1.5);
xline(meanPlanningTime + ci95_planningTime, 'r--', 'LineWidth', 1.5);
xlabel('规划时间 (秒)'); ylabel('频次');
title(sprintf('规划时间分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPlanningTime, meanPlanningTime - ci95_planningTime, meanPlanningTime + ci95_planningTime));
grid on;

subplot(2, 2, 2);
histogram(validPathLengths, 15, 'FaceColor', [0.8, 0.4, 0.2]);
hold on;
xline(meanPathLength, 'r-', 'LineWidth', 2);
xline(meanPathLength - ci95_pathLength, 'r--', 'LineWidth', 1.5);
xline(meanPathLength + ci95_pathLength, 'r--', 'LineWidth', 1.5);
xlabel('路径长度'); ylabel('频次');
title(sprintf('原始路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanPathLength, meanPathLength - ci95_pathLength, meanPathLength + ci95_pathLength));
grid on;

subplot(2, 2, 3);
histogram(validClippedPathLengths, 15, 'FaceColor', [0.6, 0.4, 0.8]);
hold on;
xline(meanClippedPathLength, 'r-', 'LineWidth', 2);
xline(meanClippedPathLength - ci95_clippedPathLength, 'r--', 'LineWidth', 1.5);
xline(meanClippedPathLength + ci95_clippedPathLength, 'r--', 'LineWidth', 1.5);
xlabel('剪裁路径长度'); ylabel('频次');
title(sprintf('剪裁路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanClippedPathLength, meanClippedPathLength - ci95_clippedPathLength, meanClippedPathLength + ci95_clippedPathLength));
grid on;

subplot(2, 2, 4);
histogram(validSamplingEfficiency, 15, 'FaceColor', [0.4, 0.8, 0.4]);
hold on;
xline(meanSamplingEfficiency, 'r-', 'LineWidth', 2);
xline(meanSamplingEfficiency - ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xline(meanSamplingEfficiency + ci95_samplingEfficiency, 'r--', 'LineWidth', 1.5);
xlabel('采样效率 (%)'); ylabel('频次');
title(sprintf('采样效率分布\n均值=%.2f%%, 95%%CI=[%.2f%%, %.2f%%]', ...
    meanSamplingEfficiency, meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency));
grid on;

sgtitle(sprintf('单向RRT* + 贪心剪裁算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. 核心函数定义（适配单向RRT*，保持原逻辑不变）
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
    
    % 新节点生成
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < eps, return; end  % 方向向量无效
    newPoint = nearestNode + (dir/dist)*min(stepsize, dist);  % 限制步长
    
    % 碰撞检测
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;
    end
    
    % 最优父节点选择（RRT*核心特性）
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
    
    % Rewire优化（RRT*核心特性）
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

function clippedPath = greedyPathClip(rawPath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    clippedPath = rawPath(1,:);  % 起点为初始节点
    currentIdx = 1;
    n = size(rawPath,1);
    
    while currentIdx < n
        % 尝试最大跳跃（当前节点到终点）
        for i = n:-1:currentIdx+1
            % 检查当前节点到第i个节点的线段是否无碰撞
            if ~isCollision(rawPath(currentIdx,:), rawPath(i,:), circleCenter, r, ...
                    cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
                clippedPath = [clippedPath; rawPath(i,:)];  % 直接连接
                currentIdx = i;  % 跳跃到第i个节点
                break;
            end
        end
        % 若无法跳跃则顺序前进（防止死循环）
        if currentIdx == size(clippedPath,1)
            currentIdx = currentIdx + 1;
            if currentIdx <= n  % 防止越界
                clippedPath = [clippedPath; rawPath(currentIdx,:)];
            else
                break;
            end
        end
    end
end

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

% 计算路径总长度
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
