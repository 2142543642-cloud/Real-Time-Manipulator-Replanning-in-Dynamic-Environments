%% 清空环境
clear; clc; close all;

%% 参数设置
start = [0, 0];               % 起点
goal = [10, 10];              % 终点
obstacles = [3, 3, 1.5;       % 障碍物: [x, y, 半径]
             7, 5, 1;
             5, 8, 1.2];
maxIter = 500;                % 最大迭代次数
stepSize = 0.8;               % 步长
goalRadius = 1.0;             % 到达目标的阈值半径
searchArea = [0, 12, 0, 12];  % 搜索区域 [xmin, xmax, ymin, ymax]
splineRes = 0.1;              % 样条插值分辨率
connectionRadius = 1.5;       % 两棵树之间的连接阈值

%% 运行Bi-RRT*算法生成初始路径
[tree1, tree2, path] = biRrtStar(start, goal, obstacles, maxIter, stepSize, goalRadius, searchArea, connectionRadius);

if isempty(path)
    disp('未找到有效路径');
    return;
end

%% 应用三次样条插值平滑路径
% 提取路径点并参数化
t = 0:1:(size(path,1)-1);  % 参数化变量
t = t / max(t);            % 归一化到[0,1]

% 分别对x和y坐标进行三次样条插值
splineX = cubicSpline(t, path(:,1));
splineY = cubicSpline(t, path(:,2));

% 生成平滑路径点
tSmooth = 0:splineRes:1;
smoothPathX = evaluateSpline(splineX, t, tSmooth);
smoothPathY = evaluateSpline(splineY, t, tSmooth);
smoothPath = [smoothPathX', smoothPathY'];

% 碰撞检查：确保平滑路径无碰撞（新增）
if checkSmoothPathCollision(smoothPath, obstacles)
    warning('平滑路径与障碍物发生碰撞，使用原始路径');
    smoothPath = path;  % 若碰撞则使用原始路径
end

%% 计算路径长度及变化率
originalLength = pathLength(path);
smoothLength = pathLength(smoothPath);
lengthDiff = smoothLength - originalLength;
changeRatio = 100 * (smoothLength/originalLength - 1);

% 确定变化类型（缩短/延长）
if changeRatio < 0
    changeText = sprintf('缩短: %.1f%%', -changeRatio);
else
    changeText = sprintf('延长: %.1f%%', changeRatio);
end

%% 可视化结果
figure('Position', [200 200 1000 600]);
hold on; axis equal; grid on;
title(['Bi-RRT*路径与三次样条平滑对比 (长度', changeText, ')'], 'FontSize', 14);

% 绘制障碍物
for i = 1:size(obstacles,1)
    theta = linspace(0, 2*pi, 100);
    x = obstacles(i,1) + obstacles(i,3)*cos(theta);
    y = obstacles(i,2) + obstacles(i,3)*sin(theta);
    fill(x, y, 'k', 'FaceAlpha', 0.3, 'EdgeColor', 'k');
end

% 绘制两棵RRT*树
% 树1（起点树）- 青色
for i = 2:size(tree1,1)
    parentIdx = tree1(i,3);
    plot([tree1(i,1), tree1(parentIdx,1)], ...
         [tree1(i,2), tree1(parentIdx,2)], 'c-', 'LineWidth', 0.5);
end

% 树2（终点树）- 品红色
for i = 2:size(tree2,1)
    parentIdx = tree2(i,3);
    plot([tree2(i,1), tree2(parentIdx,1)], ...
         [tree2(i,2), tree2(parentIdx,2)], 'm-', 'LineWidth', 0.5);
end

% 绘制Bi-RRT*初始路径（蓝色）
plot(path(:,1), path(:,2), 'b--', 'LineWidth', 1.5);

% 绘制平滑后的路径（红色）
plot(smoothPath(:,1), smoothPath(:,2), 'r-', 'LineWidth', 2);

% 绘制节点
plot(path(:,1), path(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');          % 原始路径节点
plot(tree1(:,1), tree1(:,2), 'co', 'MarkerSize', 4, 'MarkerFaceColor', 'c');        % 树1节点
plot(tree2(:,1), tree2(:,2), 'mo', 'MarkerSize', 4, 'MarkerFaceColor', 'm');        % 树2节点

% 标记起点和终点
plot(start(1), start(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(goal(1), goal(2), 'yo', 'MarkerSize', 10, 'MarkerFaceColor', 'y');
text(start(1)-0.5, start(2)-0.5, '起点');
text(goal(1)+0.3, goal(2)+0.3, '终点');

legend('障碍物', '树1 (起点)', '树2 (终点)', 'Bi-RRT*初始路径', '三次样条平滑路径', ...
       '原始路径节点', '树1节点', '树2节点', 'Location', 'best');
xlabel('X'); ylabel('Y');

%% 算法原理说明
annotation('textbox', [0.05, 0.05, 0.9, 0.15], ...
    'String', {
    'Bi-RRT*与三次样条原理：',
    '1. Bi-RRT*：从起点和终点同时生长两棵树，交替扩展并检查连接',
    '2. 三次样条：保证路径C^2连续（位置、一阶导数、二阶导数连续）',
    '3. 平滑效果：样条曲线可能比原始折线更短（减少迂回）或略长（绕开障碍物）'
    }, ...
    'EdgeColor', 'none', 'FontSize', 10, 'BackgroundColor', [0.95 0.95 0.95]);

%% 新增：平滑路径碰撞检查函数
function collision = checkSmoothPathCollision(smoothPath, obstacles)
    collision = false;
    % 检查平滑路径上连续点之间的线段是否碰撞
    for i = 1:size(smoothPath,1)-1
        if checkCollision(smoothPath(i,:), smoothPath(i+1,:), obstacles)
            collision = true;
            return;
        end
    end
end

%% Bi-RRT*算法实现（保持不变）
function [tree1, tree2, path] = biRrtStar(start, goal, obstacles, maxIter, stepSize, goalRadius, searchArea, connectionRadius)
    % 初始化两棵树: [x, y, 父节点索引, 成本]
    tree1 = [start(1), start(2), 0, 0];  % 从起点开始的树
    tree2 = [goal(1), goal(2), 0, 0];     % 从终点开始的树
    
    pathFound = false;
    path = [];
    swapTrees = false;  % 交替扩展两棵树的标志
    
    for iter = 1:maxIter
        % 交替扩展两棵树
        if swapTrees
            % 扩展终点树，朝向起点树
            [tree2, ~] = extendTree(tree2, tree1, obstacles, stepSize, searchArea);
        else
            % 扩展起点树，朝向终点树
            [tree1, ~] = extendTree(tree1, tree2, obstacles, stepSize, searchArea);
        end
        
        % 检查两棵树是否可以连接
        [connected, idx1, idx2] = checkConnection(tree1, tree2, connectionRadius, obstacles);
        if connected
            path = constructPath(tree1, tree2, idx1, idx2);
            pathFound = true;
            break;
        end
        
        swapTrees = ~swapTrees;  % 切换扩展的树
    end
    
    if ~pathFound
        warning('未找到路径');
    end
end

%% 扩展树的函数（保持不变）
function [tree, newNode] = extendTree(tree, otherTree, obstacles, stepSize, searchArea)
    newNode = [];
    % 随机采样（10%概率偏向另一棵树）
    if rand < 0.1
        % 从另一棵树中随机选择一个节点作为目标
        randIdx = randi(size(otherTree, 1));
        sample = otherTree(randIdx, 1:2);
    else
        % 随机区域采样
        sample = [searchArea(1) + rand*(searchArea(2)-searchArea(1)), ...
                  searchArea(3) + rand*(searchArea(4)-searchArea(3))];
    end
    
    % 找到最近节点
    [~, nearestIdx] = min(pdist2(tree(:,1:2), sample));
    nearest = tree(nearestIdx, 1:2);
    
    % 生成新节点
    dir = sample - nearest;
    if norm(dir) < 1e-6  % 避免零方向向量
        return;
    end
    dir = dir / norm(dir);  % 单位化方向
    newNode = nearest + stepSize * dir;  % 步长限制
    
    % 碰撞检测
    if checkCollision(nearest, newNode, obstacles)
        newNode = [];  % 碰撞则不添加该节点
        return;
    end
    
    % 寻找附近节点（半径为2*stepSize）
    nearIndices = find(pdist2(tree(:,1:2), newNode) < 2*stepSize);
    newCost = tree(nearestIdx, 4) + norm(newNode - nearest);
    parentIdx = nearestIdx;
    
    % 选择最优父节点（RRT*的核心优化）
    for i = nearIndices'
        if i == nearestIdx
            continue;
        end
        nearNode = tree(i, 1:2);
        if ~checkCollision(nearNode, newNode, obstacles)
            % 计算通过该附近节点到达新节点的成本
            cost = tree(i, 4) + norm(newNode - nearNode);
            if cost < newCost  % 找到更优路径
                newCost = cost;
                parentIdx = i;
            end
        end
    end
    
    % 添加新节点到树
    tree = [tree; [newNode(1), newNode(2), parentIdx, newCost]];
    
    % 重布线（优化现有节点的父节点）
    newNodeIdx = size(tree, 1);
    for i = nearIndices'
        if i == parentIdx || i == newNodeIdx
            continue;
        end
        nearNode = tree(i, 1:2);
        if ~checkCollision(nearNode, newNode, obstacles)
            % 计算通过新节点到达该附近节点的成本
            cost = newCost + norm(nearNode - newNode);
            if cost < tree(i, 4)  % 找到更优路径
                tree(i, 3) = newNodeIdx;  % 更新父节点
                tree(i, 4) = cost;        % 更新成本
            end
        end
    end
end

%% 检查两棵树是否可以连接（保持不变）
function [connected, idx1, idx2] = checkConnection(tree1, tree2, connectionRadius, obstacles)
    connected = false;
    idx1 = -1;
    idx2 = -1;
    
    % 计算两棵树所有节点之间的距离
    distances = pdist2(tree1(:,1:2), tree2(:,1:2));
    
    % 找到距离小于连接阈值的节点对
    [i, j] = find(distances < connectionRadius);
    
    if ~isempty(i)
        % 检查这些节点对之间是否无碰撞
        for k = 1:length(i)
            node1 = tree1(i(k), 1:2);
            node2 = tree2(j(k), 1:2);
            if ~checkCollision(node1, node2, obstacles)
                idx1 = i(k);
                idx2 = j(k);
                connected = true;
                return;
            end
        end
    end
end

%% 构建完整路径（保持不变）
function path = constructPath(tree1, tree2, idx1, idx2)
    % 从树1的连接点回溯到起点
    path1 = tree1(idx1, 1:2);
    currentIdx = idx1;
    while currentIdx ~= 1
        currentIdx = tree1(currentIdx, 3);
        path1 = [tree1(currentIdx, 1:2); path1];
    end
    
    % 从树2的连接点回溯到终点
    path2 = tree2(idx2, 1:2);
    currentIdx = idx2;
    while currentIdx ~= 1
        currentIdx = tree2(currentIdx, 3);
        path2 = [tree2(currentIdx, 1:2); path2];
    end
    
    % 合并路径（排除重复的连接点）
    path = [path1; path2(2:end, :)];
end

%% 三次样条插值函数（保持不变）
function spline = cubicSpline(t, y)
    % t: 参数化变量
    % y: 待插值的数据点
    % spline: 包含样条系数的结构体
    
    n = length(t) - 1;  % 段数
    h = diff(t);        % 步长
    
    % 创建三对角矩阵
    A = zeros(n+1, n+1);
    B = zeros(n+1, 1);
    
    % 自然边界条件: 二阶导数为零
    A(1, 1) = 1;
    A(n+1, n+1) = 1;
    
    % 填充矩阵
    for i = 2:n
        A(i, i-1) = h(i-1);
        A(i, i) = 2*(h(i-1) + h(i));
        A(i, i+1) = h(i);
        B(i) = 6*((y(i+1) - y(i))/h(i) - (y(i) - y(i-1))/h(i-1));
    end
    
    % 求解二阶导数
    M = A \ B;
    
    % 计算样条系数
    spline.coeff = zeros(n, 4);  % 每段: [a, b, c, d] 对应 a + b(x-x_i) + c(x-x_i)^2 + d(x-x_i)^3
    spline.t = t;
    spline.y = y;
    spline.M = M;
    
    for i = 1:n
        spline.coeff(i, 1) = y(i);
        spline.coeff(i, 2) = (y(i+1) - y(i))/h(i) - h(i)*(2*M(i) + M(i+1))/6;
        spline.coeff(i, 3) = M(i)/2;
        spline.coeff(i, 4) = (M(i+1) - M(i))/(6*h(i));
    end
end

%% 样条曲线求值函数（保持不变）
function y = evaluateSpline(spline, t, tEval)
    % 在tEval处求样条曲线值
    y = zeros(size(tEval));
    n = length(spline.t) - 1;
    
    for i = 1:length(tEval)
        % 找到对应的段
        if tEval(i) == spline.t(end)
            seg = n;
        else
            seg = find(spline.t <= tEval(i), 1, 'last');
        end
        
        % 计算该点的值
        dt = tEval(i) - spline.t(seg);
        y(i) = spline.coeff(seg, 1) + ...
               spline.coeff(seg, 2)*dt + ...
               spline.coeff(seg, 3)*dt^2 + ...
               spline.coeff(seg, 4)*dt^3;
    end
end

%% 碰撞检测（保持不变）
function collision = checkCollision(p1, p2, obstacles)
    collision = false;
    for i = 1:size(obstacles,1)
        center = obstacles(i,1:2);
        radius = obstacles(i,3);
        
        % 计算线段到圆心的最短距离
        v = p2 - p1;
        w = center - p1;
        t = max(0, min(1, dot(w, v)/dot(v, v)));  % 投影参数
        closest = p1 + t*v;                       % 线段上最近点
        dist = norm(closest - center);            % 最短距离
        
        if dist < radius  % 距离小于半径，发生碰撞
            collision = true;
            return;
        end
    end
end

%% 计算路径长度（保持不变）
function len = pathLength(path)
    len = 0;
    for i = 1:size(path,1)-1
        len = len + norm(path(i+1,:) - path(i,:));
    end
end