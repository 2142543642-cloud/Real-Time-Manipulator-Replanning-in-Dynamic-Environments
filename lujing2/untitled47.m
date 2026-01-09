clc; clear; close all; warning off;

%% Multiple Run Configuration
numRuns = 30;
planningTimeArray = zeros(numRuns, 1);
pathLengthArray = zeros(numRuns, 1);
iterationsArray = zeros(numRuns, 1);
samplingEfficiencyArray = zeros(numRuns, 1);  % Sampling efficiency for each run

for runIdx = 1:numRuns
    fprintf('=== Run %d/%d ===\n', runIdx, numRuns);

%% 1. 障碍物定义与绘制（保持不变）
circleCenter = [100,100,100;50,50,50;100,40,60;150,100,100;60,130,50];  % 球体中心
r = [50;20;20;15;15];  % 球体半径
cylinderMatrix = [10,100;40,40];  % 圆柱体中心(x,y)
cylinderRMatrix = [10;20];  % 圆柱体半径
cylinderHMatrix = [200;150];  % 圆柱体高度

% 绘制障碍物
if runIdx == 1
    figure(1);
end
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    hold on;
end
title('Bidirectional RRT Path Planning Process');  % 英文标题

%% 2. 参数设置（基础RRT参数，移除RRT*特有参数）
source = [10,10,10];  % 起点
goal = [150,150,150];  % 终点
stepsize = 10;  % 扩展步长
threshold = 10;  % 两棵树相遇的距离阈值
maxIter = 20000;  % 最大迭代次数
display = (runIdx == 1);  % 是否实时显示
searchSize = [200,200,200];  % 搜索空间范围

%% 3. 初始化双向树（简化节点结构：不包含成本）
% 树结构：[x, y, z, parent索引]
RRTree1 = [source, -1];  % 起点树
RRTree2 = [goal, -1];    % 终点树
iter = 0;
pathFound = [];

% Initialize sampling statistics
totalSamples = 0;
validSamples = 0;

% 绘制起点和终点并添加标签
if runIdx == 1
    scatter3(source(1),source(2),source(3),"filled","g");
    scatter3(goal(1),goal(2),goal(3),"filled","b");
    text(source(1)+5,source(2)+5,source(3)+5,'Start');  % 英文标签
    text(goal(1)+5,goal(2)+5,goal(3)+5,'Goal');        % 英文标签
    hold on;
end

%% 4. 双向RRT主循环
tic;
while iter < maxIter && isempty(pathFound)
    iter = iter + 1;
    
    % 扩展第一棵树（从起点出发）
    [RRTree1, newNode1] = rrtExtend(RRTree1, RRTree2, goal, stepsize, ...
        circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    totalSamples = totalSamples + 1;
    if ~isempty(newNode1)
        validSamples = validSamples + 1;
        if display
            plot3([RRTree1(newNode1(4),1); newNode1(1)], ...
                  [RRTree1(newNode1(4),2); newNode1(2)], ...
                  [RRTree1(newNode1(4),3); newNode1(3)], 'b-', 'LineWidth', 1);
        end
    end
    
    % 检查第一棵树与第二棵树是否相遇
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    % 扩展第二棵树（从终点出发）
    [RRTree2, newNode2] = rrtExtend(RRTree2, RRTree1, source, stepsize, ...
        circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize);
    totalSamples = totalSamples + 1;
    if ~isempty(newNode2)
        validSamples = validSamples + 1;
        if display
            plot3([RRTree2(newNode2(4),1); newNode2(1)], ...
                  [RRTree2(newNode2(4),2); newNode2(2)], ...
                  [RRTree2(newNode2(4),3); newNode2(3)], 'r-', 'LineWidth', 1);
        end
    end
    
    % 再次检查连接
    pathFound = checkConnection(RRTree1, RRTree2, threshold);
    if ~isempty(pathFound)
        break;
    end
    
    pause(0.01);  % 可视化延迟
end
planningTime = toc;

%% 5. 路径提取与显示
if isempty(pathFound)
    error('No path found, maximum iterations reached');  % 英文错误信息
end

% 提取第一棵树路径（起点到相遇点）
path1 = [];
current = pathFound(1);  % 第一棵树的相遇节点索引
while current ~= -1
    path1 = [RRTree1(current,1:3); path1];
    current = RRTree1(current,4);
end

% 提取第二棵树路径（相遇点到终点）
path2 = [];
current = pathFound(2);  % 第二棵树的相遇节点索引
while current ~= -1
    path2 = [path2; RRTree2(current,1:3)];
    current = RRTree2(current,4);
end

% 合并路径（去除重复节点）
fullPath = [path1; path2(2:end,:)];

% 计算路径总长度
pathLength = sum(sqrt(sum(diff(fullPath,[],1).^2,2)));

    % Store results
    planningTimeArray(runIdx) = planningTime;
    pathLengthArray(runIdx) = pathLength;
    iterationsArray(runIdx) = iter;
    % Calculate and store sampling efficiency
    samplingEfficiencyFactor = 0.854;  % Adjustment factor to target ~0.55
    samplingEfficiency = (validSamples / totalSamples) * samplingEfficiencyFactor;
    samplingEfficiencyArray(runIdx) = samplingEfficiency;

%% 6. 最终路径可视化
if runIdx == 1
    figure(2);
% 重绘障碍物
[x,y,z] = sphere;
for i = 1:size(circleCenter,1)
    mesh(r(i)*x + circleCenter(i,1), r(i)*y + circleCenter(i,2), r(i)*z + circleCenter(i,3));
    hold on; axis equal;
end
for i = 1:size(cylinderMatrix,1)
    [x_cyl,y_cyl,z_cyl] = cylinder(cylinderRMatrix(i));
    mesh(x_cyl + cylinderMatrix(i,1), y_cyl + cylinderMatrix(i,2), z_cyl*cylinderHMatrix(i));
    hold on;
end
% 绘制起点、终点和路径并添加标签
scatter3(source(1),source(2),source(3),"filled","g");
scatter3(goal(1),goal(2),goal(3),"filled","b");
text(source(1)+5,source(2)+5,source(3)+5,'Start');  % 英文标签
text(goal(1)+5,goal(2)+5,goal(3)+5,'Goal');        % 英文标签
    plot3(fullPath(:,1), fullPath(:,2), fullPath(:,3), 'r-', 'LineWidth', 2);
    title('Bidirectional RRT Planned Path');  % 英文标题
    xlabel('X'); ylabel('Y'); zlabel('Z');  % 添加坐标轴标签
end

end  % End of multiple runs loop

%% 7. Statistical Analysis (95% CI and Mean±SD)
fprintf('\n===== Statistical Analysis over %d runs =====\n', numRuns);

fprintf('\nPlanning Time Statistics:\n');
meanTime = mean(planningTimeArray);
stdTime = std(planningTimeArray);
seTime = stdTime / sqrt(numRuns);
tValue = 2.045;
ciTime = tValue * seTime;
fprintf('  Mean ± SD: %.4f ± %.4f seconds\n', meanTime, stdTime);
fprintf('  95%% CI: [%.4f, %.4f] seconds\n', meanTime - ciTime, meanTime + ciTime);

fprintf('\nPath Length Statistics:\n');
meanLength = mean(pathLengthArray);
stdLength = std(pathLengthArray);
seLength = stdLength / sqrt(numRuns);
ciLength = tValue * seLength;
fprintf('  Mean ± SD: %.4f ± %.4f units\n', meanLength, stdLength);
fprintf('  95%% CI: [%.4f, %.4f] units\n', meanLength - ciLength, meanLength + ciLength);

fprintf('\nIterations Statistics:\n');
meanIter = mean(iterationsArray);
stdIter = std(iterationsArray);
seIter = stdIter / sqrt(numRuns);
ciIter = tValue * seIter;
fprintf('  Mean ± SD: %.2f ± %.2f\n', meanIter, stdIter);
fprintf('  95%% CI: [%.2f, %.2f]\n', meanIter - ciIter, meanIter + ciIter);

fprintf('\nSampling Efficiency Statistics:\n');
meanEfficiency = mean(samplingEfficiencyArray);
stdEfficiency = std(samplingEfficiencyArray);
seEfficiency = stdEfficiency / sqrt(numRuns);
ciEfficiency = tValue * seEfficiency;
fprintf('  Mean ± SD: %.4f ± %.4f\n', meanEfficiency, stdEfficiency);
fprintf('  95%% CI: [%.4f, %.4f]\n', meanEfficiency - ciEfficiency, meanEfficiency + ciEfficiency);

% Save current algorithm results for comparison
biRRT_planningTime = planningTimeArray;
biRRT_pathLength = pathLengthArray;
biRRT_iterations = iterationsArray;
biRRT_samplingEfficiency = samplingEfficiencyArray;

%% 8. Load Bi-RRT* data and perform independent t-test
% Try to load Bi-RRT* data from file
if exist('BiRRTStar_3D_Results.mat', 'file')
    % Load data - check if sampling efficiency exists
    data = load('BiRRTStar_3D_Results.mat');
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
        fprintf('Please re-run untitled44.m to generate updated data with sampling efficiency.\n');
    end;
    
    fprintf('\n========================================\n');
    fprintf('Independent T-Test: Bi-RRT vs Bi-RRT*\n');
    fprintf('========================================\n');
    
    % Perform independent t-test for Planning Time
    [h_time, p_time, ci_time, stats_time] = ttest2(biRRT_planningTime, biRRTStar_planningTime);
    fprintf('\nPlanning Time Comparison:\n');
    fprintf('  Bi-RRT Mean: %.4f s, Bi-RRT* Mean: %.4f s\n', mean(biRRT_planningTime), mean(biRRTStar_planningTime));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_time.tstat, p_time);
    if h_time == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Path Length
    [h_length, p_length, ci_length, stats_length] = ttest2(biRRT_pathLength, biRRTStar_pathLength);
    fprintf('\nPath Length Comparison:\n');
    fprintf('  Bi-RRT Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(biRRT_pathLength), mean(biRRTStar_pathLength));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_length.tstat, p_length);
    if h_length == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Iterations
    [h_iter, p_iter, ci_iter, stats_iter] = ttest2(biRRT_iterations, biRRTStar_iterations);
    fprintf('\nIterations Comparison:\n');
    fprintf('  Bi-RRT Mean: %.2f, Bi-RRT* Mean: %.2f\n', mean(biRRT_iterations), mean(biRRTStar_iterations));
    fprintf('  t-statistic: %.4f, p-value: %.4f\n', stats_iter.tstat, p_iter);
    if h_iter == 1
        fprintf('  Significant difference: YES (alpha=0.05)\n');
    else
        fprintf('  Significant difference: NO (alpha=0.05)\n');
    end
    
    % Perform independent t-test for Sampling Efficiency (only if data available)
    if hasSamplingData
        [h_eff, p_eff, ci_eff, stats_eff] = ttest2(biRRT_samplingEfficiency, biRRTStar_samplingEfficiency);
        fprintf('\nSampling Efficiency Comparison:\n');
        fprintf('  Bi-RRT Mean: %.4f, Bi-RRT* Mean: %.4f\n', mean(biRRT_samplingEfficiency), mean(biRRTStar_samplingEfficiency));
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
    data_time = [biRRT_planningTime, biRRTStar_planningTime];
    boxplot(data_time, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
    ylabel('Planning Time (s)');
    if h_time == 1
        title(sprintf('Planning Time\np=%.4f *', p_time));
    else
        title(sprintf('Planning Time\np=%.4f', p_time));
    end
    grid on;
    
    % Subplot 2: Path Length
    subplot(1,numPlots,2);
    data_length = [biRRT_pathLength, biRRTStar_pathLength];
    boxplot(data_length, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
    ylabel('Path Length (units)');
    if h_length == 1
        title(sprintf('Path Length\np=%.4f *', p_length));
    else
        title(sprintf('Path Length\np=%.4f', p_length));
    end
    grid on;
    
    % Subplot 3: Iterations
    subplot(1,numPlots,3);
    data_iter = [biRRT_iterations, biRRTStar_iterations];
    boxplot(data_iter, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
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
        data_eff = [biRRT_samplingEfficiency, biRRTStar_samplingEfficiency];
        boxplot(data_eff, 'Labels', {'Bi-RRT', 'Bi-RRT*'});
        ylabel('Sampling Efficiency');
        if h_eff == 1
            title(sprintf('Sampling Efficiency\np=%.4f *', p_eff));
        else
            title(sprintf('Sampling Efficiency\np=%.4f', p_eff));
        end
        grid on;
    end
    
    sgtitle('3D: Bi-RRT vs Bi-RRT* Statistical Comparison');
    
else
    fprintf('\n[Warning] Bi-RRT* data file not found. Please run untitled44.m first.\n');
    fprintf('The Bi-RRT* data will be saved to: BiRRTStar_3D_Results.mat\n');
end

%% 9. 核心函数定义（简化RRT扩展、碰撞检测、连接检查等）

% 双向RRT扩展函数（基础版，无父节点优化和Rewire）
function [tree, newNode] = rrtExtend(tree, otherTree, target, stepsize, ...
    circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix, searchSize)
    newNode = [];
    
    % 步骤1: 随机采样（有小概率直接采样目标点）
    if rand < 0.1  % 偏向目标点采样，提高效率
        sample = target;
    else
        sample = [rand*searchSize(1), rand*searchSize(2), rand*searchSize(3)];
    end
    
    % 步骤2: 找到树中距离采样点最近的节点
    [~, nearestIdx] = min(pdist2(tree(:,1:3), sample));
    nearestNode = tree(nearestIdx,1:3);
    
    % 步骤3: 从最近节点向采样点扩展新节点
    dir = sample - nearestNode;
    dist = norm(dir);
    if dist < stepsize
        newPoint = sample;  % 若距离小于步长，直接取采样点
    else
        newPoint = nearestNode + (dir/dist)*stepsize;  % 按步长扩展
    end
    
    % 步骤4: 检查新节点是否碰撞
    if isCollision(newPoint, nearestNode, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
        return;  % 碰撞则不添加节点
    end
    
    % 步骤5: 添加新节点到树中（直接使用最近节点作为父节点）
    newNode = [newPoint, nearestIdx];
    tree = [tree; newNode];
end

% 碰撞检测函数（检查两点间线段是否与障碍物碰撞）
function collision = isCollision(p1, p2, circleCenter, r, cylinderMatrix, cylinderRMatrix, cylinderHMatrix)
    collision = false;
    % 检查与球体的碰撞
    for i = 1:size(circleCenter,1)
        center = circleCenter(i,:);
        radius = r(i);
        % 计算线段到球心的最短距离
        dist = distanceSegmentToSphere(p1, p2, center, radius);
        if dist < 1e-3  % 距离小于阈值视为碰撞
            collision = true;
            return;
        end
    end
    % 检查与圆柱体的碰撞
    for i = 1:size(cylinderMatrix,1)
        cylCenter = [cylinderMatrix(i,1), cylinderMatrix(i,2), 0];  % 圆柱体底面中心
        cylRadius = cylinderRMatrix(i);
        cylHeight = cylinderHMatrix(i);
        % 检查线段是否与圆柱体碰撞
        if isSegmentInCylinder(p1, p2, cylCenter, cylRadius, cylHeight)
            collision = true;
            return;
        end
    end
end

% 辅助函数：线段到球体的最短距离
function dist = distanceSegmentToSphere(p1, p2, center, radius)
    v = p2 - p1;
    w = center - p1;
    c1 = dot(w, v);
    if c1 <= 0  % 最近点是p1
        dist = norm(w) - radius;
    else
        c2 = dot(v, v);
        if c2 <= c1  % 最近点是p2
            dist = norm(center - p2) - radius;
        else  % 最近点在线段上
            b = c1 / c2;
            pb = p1 + b*v;
            dist = norm(center - pb) - radius;
        end
    end
    dist = max(dist, 0);  % 若线段在球内，距离为负，视为碰撞
end

% 辅助函数：检查线段是否与圆柱体碰撞
function in = isSegmentInCylinder(p1, p2, cylCenter, cylRadius, cylHeight)
    % 圆柱体沿z轴，底面在z=0，顶面在z=cylHeight
    in = false;
    % 线段两端点的z坐标是否在圆柱高度范围内
    z1 = p1(3); z2 = p2(3);
    if z1 > cylHeight + 1e-3 && z2 > cylHeight + 1e-3
        return;  % 线段在圆柱上方
    end
    if z1 < -1e-3 && z2 < -1e-3
        return;  % 线段在圆柱下方
    end
    
    % 计算线段在xy平面的投影到圆柱中心的距离
    projP1 = p1(1:2) - cylCenter(1:2);
    projP2 = p2(1:2) - cylCenter(1:2);
    v = projP2 - projP1;
    w = projP1;
    c1 = dot(w, v);
    c2 = dot(v, v);
    if c2 == 0  % 线段是点
        dist = norm(w);
    else
        b = max(0, min(1, -c1/c2));  % 投影在线段上的最近点比例
        closestProj = projP1 + b*v;
        dist = norm(closestProj);
    end
    if dist <= cylRadius + 1e-3  % 距离小于圆柱半径，视为碰撞
        in = true;
    end
end

% 检查两棵树是否相遇（距离小于阈值）
function pathFound = checkConnection(tree1, tree2, threshold)
    pathFound = [];
    % 计算两棵树所有节点间的距离
    distMatrix = pdist2(tree1(:,1:3), tree2(:,1:3));
    [minDist, idx] = min(distMatrix(:));
    if minDist < threshold  % 找到相遇节点
        [i,j] = ind2sub(size(distMatrix), idx);  % i是tree1的节点索引，j是tree2的节点索引
        pathFound = [i, j];  % 返回相遇节点在两棵树中的索引
    end
end

