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

%% 2.5 统计运行配置
numRuns = 30;

%% 2.6 统计数据存储
planningTimes = zeros(numRuns, 1);
pathLengths = zeros(numRuns, 1);
splinePathLengths = zeros(numRuns, 1);
samplingEfficiency = zeros(numRuns, 1);

%% 3. 多次运行进行统计分析
for runIdx = 1:numRuns
    fprintf('运行 %d/%d...\n', runIdx, numRuns);
    
    % 初始化双树
    RRTree1 = [source, -1];
    RRTree2 = [goal, -1];
    iter = 0;
    pathFound = [];
    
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

    %% 4. 双向RRT主循环
    tic;
    while iter < maxIter && isempty(pathFound)
        iter = iter + 1;
        
        % 交替扩展两棵树
        if mod(iter, 2) == 1
            [RRTree1, newNode1, samples1] = rrtExtend(RRTree1, RRTree2, goal, stepsize, ...
                circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
            totalSamples = totalSamples + samples1.total;
            validSamples = validSamples + samples1.valid;
            if ~isempty(samples1.point)
                sampleHistory = [sampleHistory; samples1.point];
            end
            
            if ~isempty(newNode1) && display
                plot3([RRTree1(newNode1(4),1); newNode1(1)], ...
                      [RRTree1(newNode1(4),2); newNode1(2)], ...
                      [RRTree1(newNode1(4),3); newNode1(3)], 'b-', 'LineWidth', 1);
            end
        else
            [RRTree2, newNode2, samples2] = rrtExtend(RRTree2, RRTree1, source, stepsize, ...
                circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
            totalSamples = totalSamples + samples2.total;
            validSamples = validSamples + samples2.valid;
            if ~isempty(samples2.point)
                sampleHistory = [sampleHistory; samples2.point];
            end
            
            if ~isempty(newNode2) && display
                plot3([RRTree2(newNode2(4),1); newNode2(1)], ...
                      [RRTree2(newNode2(4),2); newNode2(2)], ...
                      [RRTree2(newNode2(4),3); newNode2(3)], 'r-', 'LineWidth', 1);
            end
        end
        
        % 检查两棵树是否连接
        pathFound = checkConnection(RRTree1, RRTree2, threshold);
        
        if display, pause(0.01); end
    end
    planningTime = toc;

    %% 5. 路径提取与样条平滑
    if isempty(pathFound)
        fprintf('警告：第 %d 次运行未找到路径\n', runIdx);
        planningTimes(runIdx) = NaN;
        pathLengths(runIdx) = NaN;
        splinePathLengths(runIdx) = NaN;
        samplingEfficiency(runIdx) = NaN;
        continue;
    end
    
    % 提取原始路径
    path1 = [];
    current = pathFound(1);
    while current ~= -1
        path1 = [RRTree1(current,1:3); path1];
        current = RRTree1(current,4);
    end
    
    path2 = [];
    current = pathFound(2);
    while current ~= -1
        path2 = [path2; RRTree2(current,1:3)];
        current = RRTree2(current,4);
    end
    
    rawPath = [path1; path2];
    
    % 三次样条插值平滑（降低插值密度避免路径膨胀）
    splinePath = cubicSplineInterpolation(rawPath, 5);
    
    % 验证平滑路径无碰撞
    if ~checkFullPathCollision(splinePath, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        splinePath = rawPath;
    end
    
    % 记录统计数据
    planningTimes(runIdx) = planningTime;
    pathLengths(runIdx) = calculatePathLength(rawPath);
    splinePathLengths(runIdx) = calculatePathLength(splinePath);
    if totalSamples > 0
        samplingEfficiency(runIdx) = validSamples / totalSamples * 100;
    else
        samplingEfficiency(runIdx) = 0;
    end
    
    % 仅在第一次运行时保存路径用于可视化
    if runIdx == 1
        finalRawPath = rawPath;
        finalSplinePath = splinePath;
        finalSampleHistory = sampleHistory;
    end
end  % 结束多次运行循环

%% 5.5. 统计分析：计算均值和95%置信区间
fprintf('\n========== 统计分析结果 (双向RRT + 样条) ==========\n');

% 移除NaN值
validPlanningTimes = planningTimes(~isnan(planningTimes));
validPathLengths = pathLengths(~isnan(pathLengths));
validSplinePathLengths = splinePathLengths(~isnan(splinePathLengths));
validSamplingEfficiency = samplingEfficiency(~isnan(samplingEfficiency));

% 计算均值和标准差
meanPlanningTime = mean(validPlanningTimes);
meanPathLength = mean(validPathLengths);
meanSplinePathLength = mean(validSplinePathLengths);
meanSamplingEfficiency = mean(validSamplingEfficiency);

stdPlanningTime = std(validPlanningTimes);
stdPathLength = std(validPathLengths);
stdSplinePathLength = std(validSplinePathLengths);
stdSamplingEfficiency = std(validSamplingEfficiency);

% 计算95%置信区间
alpha_level = 0.05;
n1 = length(validPlanningTimes);
n2 = length(validPathLengths);
n3 = length(validSplinePathLengths);
n4 = length(validSamplingEfficiency);

ci95_planningTime = tinv(1-alpha_level/2, max(n1-1,1)) * stdPlanningTime / sqrt(n1);
ci95_pathLength = tinv(1-alpha_level/2, max(n2-1,1)) * stdPathLength / sqrt(n2);
ci95_splinePathLength = tinv(1-alpha_level/2, max(n3-1,1)) * stdSplinePathLength / sqrt(n3);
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

fprintf('\n样条平滑路径长度:\n');
fprintf('  均值: %.4f ± %.4f (95%% CI: [%.4f, %.4f])\n', ...
    meanSplinePathLength, ci95_splinePathLength, ...
    meanSplinePathLength - ci95_splinePathLength, meanSplinePathLength + ci95_splinePathLength);

fprintf('\n采样效率 (%%):\n');
fprintf('  均值: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', ...
    meanSamplingEfficiency, ci95_samplingEfficiency, ...
    meanSamplingEfficiency - ci95_samplingEfficiency, meanSamplingEfficiency + ci95_samplingEfficiency);
fprintf('===================================\n\n');

% 保存数据供显著性检验使用（双向RRT系列对比）
save('results_birrt_spline.mat', 'validPlanningTimes', 'validPathLengths', ...
    'validSplinePathLengths', 'validSamplingEfficiency');

%% 5.6. 显著性检验：与其他双向RRT方法对比
fprintf('\n========== 显著性检验 (双向RRT系列) ==========\n');
fprintf('本方法：样条平滑\n\n');

% 检查其他方法的数据
file_noopt = exist('results_birrt_noopt.mat', 'file');
file_greedy = exist('results_birrt_greedy.mat', 'file');

if file_noopt || file_greedy
    fprintf('【最终路径长度对比】\n');
    fprintf('本方法 (样条):     均值=%.2f\n', meanSplinePathLength);
    
    if file_noopt
        data_noopt = load('results_birrt_noopt.mat');
        [~, p_noopt] = ttest(validSplinePathLengths, data_noopt.validPathLengths);
        delta = mean(validSplinePathLengths) - mean(data_noopt.validPathLengths);
        pct = delta / mean(data_noopt.validPathLengths) * 100;
        fprintf('  vs 无优化:       均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_noopt.validPathLengths), delta, pct, p_noopt, getSignificanceLabel(p_noopt));
    end
    
    if file_greedy
        data_greedy = load('results_birrt_greedy.mat');
        [~, p_greedy] = ttest(validSplinePathLengths, data_greedy.validClippedPathLengths);
        delta = mean(validSplinePathLengths) - mean(data_greedy.validClippedPathLengths);
        pct = delta / mean(validSplinePathLengths) * 100;
        fprintf('  vs 贪心剪裁:     均值=%.2f, Δ=%.2f(%.1f%%), p=%.4f %s\n', ...
            mean(data_greedy.validClippedPathLengths), delta, pct, p_greedy, getSignificanceLabel(p_greedy));
    end
    
    fprintf('\n说明：*** p<0.001, ** p<0.01, * p<0.05, ns p>=0.05\n');
else
    fprintf('提示：运行其他方法后可看到对比结果\n');
end
fprintf('==========================================\n\n');

clear alpha_level n1 n2 n3 n4;

%% 6. 最终可视化（删除文字/数字，保留英文标题与完整坐标轴）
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

% 绘制核心元素（无文字标注）
scatter3(finalSampleHistory(:,1), finalSampleHistory(:,2), finalSampleHistory(:,3), 5, 'y.', 'filled');
scatter3(source(1),source(2),source(3),60,"filled","g","MarkerEdgeColor","k");
scatter3(goal(1),goal(2),goal(3),60,"filled","b","MarkerEdgeColor","k");
plot3(finalRawPath(:,1), finalRawPath(:,2), finalRawPath(:,3), 'k--', 'LineWidth', 1.5);
plot3(finalSplinePath(:,1), finalSplinePath(:,2), finalSplinePath(:,3), 'r-', 'LineWidth', 2);

% 保留英文标题，删除legend（图例文字）和text（统计数字）
title('Bidirectional RRT Path Optimization Result (Cubic Spline Smoothing Only)');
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
histogram(validSplinePathLengths, 15, 'FaceColor', [0.6, 0.4, 0.8]);
hold on;
xline(meanSplinePathLength, 'r-', 'LineWidth', 2);
xline(meanSplinePathLength - ci95_splinePathLength, 'r--', 'LineWidth', 1.5);
xline(meanSplinePathLength + ci95_splinePathLength, 'r--', 'LineWidth', 1.5);
xlabel('样条路径长度'); ylabel('频次');
title(sprintf('样条平滑路径长度分布\n均值=%.4f, 95%%CI=[%.4f, %.4f]', ...
    meanSplinePathLength, meanSplinePathLength - ci95_splinePathLength, meanSplinePathLength + ci95_splinePathLength));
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

sgtitle(sprintf('双向RRT + 样条算法性能统计 (基于%d次运行)', numRuns), 'FontSize', 14, 'FontWeight', 'bold');

%% 7. 核心函数定义（保留必要函数）
% RRT扩展函数
function [tree, newNode, samples] = rrtExtend(tree, otherTree, target, stepsize, ...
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
    
    % 添加新节点
    newNode = [newPoint, nearestIdx];
    tree = [tree; newNode];
    samples.valid = 1;
end

% 三次样条插值函数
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

% 碰撞检测函数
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

% 全路径碰撞检查
function valid = checkFullPathCollision(path, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    valid = true;
    for i = 1:size(path,1)-1
        if isCollision(path(i,:), path(i+1,:), circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
            valid = false;
            return;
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
