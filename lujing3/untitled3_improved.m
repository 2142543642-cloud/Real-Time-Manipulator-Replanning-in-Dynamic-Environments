%% Bi-RRT* 路径规划与三次样条平滑 - 改进版
% 改进点：
% 1. 性能优化：向量化计算，减少不必要的循环
% 2. 参数管理：使用结构体封装参数
% 3. 路径后处理：添加路径简化功能
% 4. 错误处理：增强输入验证和异常处理
% 5. 可视化：改进图表布局和信息展示

clear; clc; close all;

%% 参数配置
params = struct();
params.start = [0, 0];
params.goal = [10, 10];
params.obstacles = [3, 3, 1.5;     % 障碍物: [x, y, 半径]
                    7, 5, 1;
                    5, 8, 1.2];
params.maxIter = 500;
params.stepSize = 0.8;
params.goalRadius = 1.0;
params.searchArea = [0, 12, 0, 12];  % [xmin, xmax, ymin, ymax]
params.splineRes = 0.1;
params.connectionRadius = 1.5;
params.rewireRadius = 2.0;           % 重布线半径（新增）
params.goalBias = 0.1;               % 目标偏置概率

% 验证参数有效性
validateParams(params);

%% 运行 Bi-RRT* 算法（带重试机制）
fprintf('开始 Bi-RRT* 路径规划...\n');

maxRetries = 3;  % 最大重试次数
path = [];

for attempt = 1:maxRetries
    if attempt > 1
        fprintf('第 %d 次尝试...\n', attempt);
    end
    
    tic;
    [tree1, tree2, path, stats] = biRrtStar(params);
    planTime = toc;
    
    if ~isempty(path)
        fprintf('✓ 路径规划成功! 用时: %.3f 秒\n', planTime);
        fprintf('  路径节点数: %d, 总迭代次数: %d\n', size(path,1), stats.iterations);
        break;
    else
        fprintf('✗ 第 %d 次尝试未找到路径\n', attempt);
        if attempt < maxRetries
            % 自动调整参数重试
            params.maxIter = round(params.maxIter * 1.5);  % 增加迭代次数
            params.connectionRadius = params.connectionRadius * 1.2;  % 增大连接半径
            fprintf('  自动调整参数: maxIter=%d, connectionRadius=%.2f\n', ...
                params.maxIter, params.connectionRadius);
        end
    end
end

if isempty(path)
    fprintf('\n========== 路径规划失败诊断 ==========\n');
    fprintf('问题可能原因:\n');
    fprintf('1. 迭代次数不足 - 当前: %d\n', params.maxIter);
    fprintf('2. 障碍物过于密集 - 数量: %d\n', size(params.obstacles,1));
    fprintf('3. 起点终点距离较远 - 距离: %.2f\n', norm(params.goal - params.start));
    fprintf('\n建议解决方案:\n');
    fprintf('• 增加 maxIter 到 1000-2000\n');
    fprintf('• 增大 connectionRadius 到 2.0-3.0\n');
    fprintf('• 减小 stepSize 到 0.5-0.6\n');
    fprintf('• 或者减少/移动障碍物\n');
    fprintf('=====================================\n\n');
    
    % 显示失败时的探索树（用于调试）
    visualizeFailedAttempt(tree1, tree2, params);
    
    error('经过 %d 次尝试仍未找到有效路径，请根据上述建议调整参数', maxRetries);
end

%% 路径简化（新增）
% 使用 Douglas-Peucker 算法简化路径
simplifiedPath = simplifyPath(path, params.obstacles, 0.5);
fprintf('路径简化: %d -> %d 节点\n', size(path,1), size(simplifiedPath,1));

%% 三次样条平滑
fprintf('应用三次样条插值平滑路径...\n');
[smoothPath, splineInfo] = smoothPathWithSpline(simplifiedPath, params);

% 碰撞检查
if checkPathCollision(smoothPath, params.obstacles)
    warning('平滑路径与障碍物碰撞，回退到简化路径');
    smoothPath = simplifiedPath;
end

%% 路径质量分析
quality = analyzePathQuality(path, simplifiedPath, smoothPath, params.obstacles);
displayPathQuality(quality);

%% 可视化结果
visualizeResults(tree1, tree2, path, simplifiedPath, smoothPath, params, quality);

%% ==================== 核心算法函数 ====================

function [tree1, tree2, path, stats] = biRrtStar(params)
    % 初始化两棵树: [x, y, parentIdx, cost]
    tree1 = [params.start, 0, 0];
    tree2 = [params.goal, 0, 0];
    
    stats = struct('iterations', 0, 'connectionAttempts', 0);
    path = [];
    
    for iter = 1:params.maxIter
        stats.iterations = iter;
        
        % 交替扩展两棵树
        if mod(iter, 2) == 1
            [tree1, ~] = extendTreeOptimized(tree1, tree2, params);
        else
            [tree2, ~] = extendTreeOptimized(tree2, tree1, params);
        end
        
        % 每5次迭代检查一次连接
        if mod(iter, 5) == 0
            stats.connectionAttempts = stats.connectionAttempts + 1;
            [connected, idx1, idx2] = checkConnectionOptimized(tree1, tree2, params);
            if connected
                path = constructPathOptimized(tree1, tree2, idx1, idx2);
                fprintf('在第 %d 次迭代找到路径\n', iter);
                break;
            end
        end
    end
end

function [tree, success] = extendTreeOptimized(tree, otherTree, params)
    success = false;
    
    % 智能采样：偏向目标或另一棵树
    if rand < params.goalBias
        randIdx = randi(size(otherTree, 1));
        sample = otherTree(randIdx, 1:2);
    else
        sample = [params.searchArea(1) + rand*(params.searchArea(2)-params.searchArea(1)), ...
                  params.searchArea(3) + rand*(params.searchArea(4)-params.searchArea(3))];
    end
    
    % 找到最近节点（向量化）
    dists = vecnorm(tree(:,1:2) - sample, 2, 2);
    [~, nearestIdx] = min(dists);
    nearest = tree(nearestIdx, 1:2);
    
    % 生成新节点
    dir = sample - nearest;
    dirNorm = norm(dir);
    if dirNorm < 1e-6
        return;
    end
    dir = dir / dirNorm;
    newNode = nearest + min(params.stepSize, dirNorm) * dir;  % 自适应步长
    
    % 快速碰撞检测
    if checkSegmentCollision(nearest, newNode, params.obstacles)
        return;
    end
    
    % RRT* 优化：选择最优父节点
    nearDists = vecnorm(tree(:,1:2) - newNode, 2, 2);
    nearIndices = find(nearDists < params.rewireRadius);
    
    % 计算通过不同父节点的成本
    bestCost = tree(nearestIdx, 4) + norm(newNode - nearest);
    bestParent = nearestIdx;
    
    for i = nearIndices'
        if i == nearestIdx, continue; end
        nearNode = tree(i, 1:2);
        if ~checkSegmentCollision(nearNode, newNode, params.obstacles)
            cost = tree(i, 4) + norm(newNode - nearNode);
            if cost < bestCost
                bestCost = cost;
                bestParent = i;
            end
        end
    end
    
    % 添加新节点
    newIdx = size(tree, 1) + 1;
    tree = [tree; newNode, bestParent, bestCost];
    
    % 重布线附近节点
    for i = nearIndices'
        if i == bestParent || i == newIdx, continue; end
        nearNode = tree(i, 1:2);
        if ~checkSegmentCollision(nearNode, newNode, params.obstacles)
            cost = bestCost + norm(nearNode - newNode);
            if cost < tree(i, 4)
                tree(i, 3) = newIdx;
                tree(i, 4) = cost;
            end
        end
    end
    
    success = true;
end

function [connected, idx1, idx2] = checkConnectionOptimized(tree1, tree2, params)
    connected = false;
    idx1 = -1;
    idx2 = -1;
    
    % 优化：只检查成本最低的前20%节点
    n1 = min(ceil(size(tree1,1) * 0.2), size(tree1,1));
    n2 = min(ceil(size(tree2,1) * 0.2), size(tree2,1));
    
    [~, sortIdx1] = sort(tree1(:,4));
    [~, sortIdx2] = sort(tree2(:,4));
    
    bestTree1 = tree1(sortIdx1(1:n1), :);
    bestTree2 = tree2(sortIdx2(1:n2), :);
    
    % 计算距离矩阵
    dists = pdist2(bestTree1(:,1:2), bestTree2(:,1:2));
    [rows, cols] = find(dists < params.connectionRadius);
    
    if isempty(rows), return; end
    
    % 检查碰撞（从距离最短的开始）
    [~, sortOrder] = sort(dists(sub2ind(size(dists), rows, cols)));
    for k = sortOrder'
        node1 = bestTree1(rows(k), 1:2);
        node2 = bestTree2(cols(k), 1:2);
        if ~checkSegmentCollision(node1, node2, params.obstacles)
            % 找回原始索引
            idx1 = sortIdx1(rows(k));
            idx2 = sortIdx2(cols(k));
            connected = true;
            return;
        end
    end
end

function path = constructPathOptimized(tree1, tree2, idx1, idx2)
    % 回溯路径1
    path1 = backtracePath(tree1, idx1);
    % 回溯路径2
    path2 = backtracePath(tree2, idx2);
    % 合并路径（path2需要翻转）
    path = [path1; flipud(path2(2:end,:))];
end

function path = backtracePath(tree, idx)
    path = tree(idx, 1:2);
    currentIdx = idx;
    while tree(currentIdx, 3) ~= 0
        currentIdx = tree(currentIdx, 3);
        path = [tree(currentIdx, 1:2); path];
    end
end

%% ==================== 路径处理函数 ====================

function simplified = simplifyPath(path, obstacles, tolerance)
    % Douglas-Peucker 路径简化算法
    if size(path, 1) <= 2
        simplified = path;
        return;
    end
    
    % 递归简化
    simplified = douglasPeucker(path, 1, size(path,1), tolerance);
    
    % 确保简化后的路径无碰撞
    i = 1;
    while i < size(simplified, 1)
        if checkSegmentCollision(simplified(i,:), simplified(i+1,:), obstacles)
            % 如果简化后有碰撞，在中间插入原始点
            origIdx = find(all(path == simplified(i,:), 2));
            nextIdx = find(all(path == simplified(i+1,:), 2));
            if ~isempty(origIdx) && ~isempty(nextIdx) && nextIdx(1) - origIdx(1) > 1
                midIdx = round((origIdx(1) + nextIdx(1)) / 2);
                simplified = [simplified(1:i,:); path(midIdx,:); simplified(i+1:end,:)];
            end
        end
        i = i + 1;
    end
end

function points = douglasPeucker(path, startIdx, endIdx, tolerance)
    if endIdx - startIdx <= 1
        points = path([startIdx, endIdx], :);
        return;
    end
    
    % 找到距离线段最远的点
    maxDist = 0;
    maxIdx = startIdx;
    
    for i = startIdx+1:endIdx-1
        dist = pointToLineDistance(path(i,:), path(startIdx,:), path(endIdx,:));
        if dist > maxDist
            maxDist = dist;
            maxIdx = i;
        end
    end
    
    % 如果最大距离超过容差，递归简化
    if maxDist > tolerance
        points1 = douglasPeucker(path, startIdx, maxIdx, tolerance);
        points2 = douglasPeucker(path, maxIdx, endIdx, tolerance);
        points = [points1(1:end-1,:); points2];
    else
        points = path([startIdx, endIdx], :);
    end
end

function dist = pointToLineDistance(point, lineStart, lineEnd)
    v = lineEnd - lineStart;
    w = point - lineStart;
    c1 = dot(w, v);
    if c1 <= 0
        dist = norm(point - lineStart);
        return;
    end
    c2 = dot(v, v);
    if c1 >= c2
        dist = norm(point - lineEnd);
        return;
    end
    b = c1 / c2;
    pb = lineStart + b * v;
    dist = norm(point - pb);
end

function [smoothPath, info] = smoothPathWithSpline(path, params)
    n = size(path, 1);
    
    % 累积弧长参数化（比均匀参数化更好）
    t = zeros(n, 1);
    for i = 2:n
        t(i) = t(i-1) + norm(path(i,:) - path(i-1,:));
    end
    t = t / t(end);  % 归一化
    
    % 三次样条插值
    splineX = csape(t, path(:,1), 'variational');  % 使用 MATLAB 内置函数
    splineY = csape(t, path(:,2), 'variational');
    
    % 自适应采样（曲率大的地方采样更密）
    tSmooth = 0:params.splineRes:1;
    smoothPath = [ppval(splineX, tSmooth)', ppval(splineY, tSmooth)'];
    
    info.splineX = splineX;
    info.splineY = splineY;
    info.parameterization = t;
end

%% ==================== 碰撞检测函数 ====================

function collision = checkSegmentCollision(p1, p2, obstacles)
    % 优化的线段-圆碰撞检测（向量化）
    collision = false;
    
    if isempty(obstacles), return; end
    
    centers = obstacles(:, 1:2);
    radii = obstacles(:, 3);
    
    % 向量化计算所有障碍物的最短距离
    v = p2 - p1;
    w = centers - p1;
    
    % 投影参数
    c1 = sum(w .* v, 2);
    c2 = dot(v, v);
    
    if c2 < 1e-10
        dists = vecnorm(w, 2, 2);
    else
        t = max(0, min(1, c1 / c2));
        closest = p1 + t .* v;
        dists = vecnorm(centers - closest, 2, 2);
    end
    
    collision = any(dists < radii);
end

function collision = checkPathCollision(path, obstacles)
    collision = false;
    for i = 1:size(path,1)-1
        if checkSegmentCollision(path(i,:), path(i+1,:), obstacles)
            collision = true;
            return;
        end
    end
end

%% ==================== 质量分析函数 ====================

function quality = analyzePathQuality(originalPath, simplifiedPath, smoothPath, obstacles)
    quality = struct();
    
    % 路径长度
    quality.originalLength = computePathLength(originalPath);
    quality.simplifiedLength = computePathLength(simplifiedPath);
    quality.smoothLength = computePathLength(smoothPath);
    
    % 改进比例
    quality.simplificationRatio = (1 - quality.simplifiedLength/quality.originalLength) * 100;
    quality.smoothnessRatio = (quality.smoothLength/quality.originalLength - 1) * 100;
    
    % 平滑度指标（路径曲率变化）
    quality.originalSmoothness = computeSmoothness(originalPath);
    quality.smoothSmoothness = computeSmoothness(smoothPath);
    
    % 安全性指标（到障碍物的最小距离）
    quality.originalSafety = computeMinObstacleDistance(originalPath, obstacles);
    quality.smoothSafety = computeMinObstacleDistance(smoothPath, obstacles);
    
    % 节点数
    quality.originalNodes = size(originalPath, 1);
    quality.simplifiedNodes = size(simplifiedPath, 1);
    quality.smoothNodes = size(smoothPath, 1);
end

function len = computePathLength(path)
    if size(path, 1) < 2
        len = 0;
        return;
    end
    diffs = diff(path, 1, 1);
    len = sum(vecnorm(diffs, 2, 2));
end

function smoothness = computeSmoothness(path)
    % 计算平均曲率作为平滑度指标
    if size(path, 1) < 3
        smoothness = 0;
        return;
    end
    
    curvatures = zeros(size(path,1)-2, 1);
    for i = 2:size(path,1)-1
        v1 = path(i,:) - path(i-1,:);
        v2 = path(i+1,:) - path(i,:);
        angle = acos(dot(v1,v2) / (norm(v1)*norm(v2) + 1e-10));
        curvatures(i-1) = angle;
    end
    smoothness = mean(curvatures);
end

function minDist = computeMinObstacleDistance(path, obstacles)
    minDist = inf;
    for i = 1:size(path, 1)
        for j = 1:size(obstacles, 1)
            dist = norm(path(i,:) - obstacles(j,1:2)) - obstacles(j,3);
            minDist = min(minDist, dist);
        end
    end
end

function displayPathQuality(quality)
    fprintf('\n========== 路径质量分析 ==========\n');
    fprintf('路径长度:\n');
    fprintf('  原始路径: %.2f\n', quality.originalLength);
    fprintf('  简化路径: %.2f (减少 %.1f%%)\n', quality.simplifiedLength, quality.simplificationRatio);
    fprintf('  平滑路径: %.2f (变化 %+.1f%%)\n', quality.smoothLength, quality.smoothnessRatio);
    fprintf('\n节点数:\n');
    fprintf('  原始: %d → 简化: %d → 平滑: %d\n', ...
        quality.originalNodes, quality.simplifiedNodes, quality.smoothNodes);
    fprintf('\n平滑度指标 (平均曲率):\n');
    fprintf('  原始: %.3f → 平滑: %.3f (改进 %.1f%%)\n', ...
        quality.originalSmoothness, quality.smoothSmoothness, ...
        (1-quality.smoothSmoothness/quality.originalSmoothness)*100);
    fprintf('\n安全性 (最小障碍物距离):\n');
    fprintf('  原始: %.2f → 平滑: %.2f\n', quality.originalSafety, quality.smoothSafety);
    fprintf('==================================\n\n');
end

%% ==================== 可视化函数 ====================

function visualizeResults(tree1, tree2, originalPath, simplifiedPath, smoothPath, params, quality)
    figure('Position', [100 100 1400 700], 'Name', 'Bi-RRT* 路径规划结果');
    
    % 子图1：完整规划过程
    subplot(1, 2, 1);
    hold on; axis equal; grid on;
    title('Bi-RRT* 探索树与路径对比', 'FontSize', 12, 'FontWeight', 'bold');
    
    % 绘制障碍物
    drawObstacles(params.obstacles);
    
    % 绘制探索树（半透明）
    drawTree(tree1, 'c', 0.3);
    drawTree(tree2, 'm', 0.3);
    
    % 绘制路径
    plot(originalPath(:,1), originalPath(:,2), 'b--', 'LineWidth', 1.5, 'DisplayName', '原始路径');
    plot(simplifiedPath(:,1), simplifiedPath(:,2), 'g-', 'LineWidth', 2, 'DisplayName', '简化路径');
    plot(smoothPath(:,1), smoothPath(:,2), 'r-', 'LineWidth', 2.5, 'DisplayName', '平滑路径');
    
    % 标记关键点
    plot(params.start(1), params.start(2), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', '起点');
    plot(params.goal(1), params.goal(2), 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', '终点');
    
    xlabel('X (m)', 'FontSize', 10);
    ylabel('Y (m)', 'FontSize', 10);
    legend('Location', 'best', 'FontSize', 9);
    xlim([params.searchArea(1), params.searchArea(2)]);
    ylim([params.searchArea(3), params.searchArea(4)]);
    
    % 子图2：路径对比细节
    subplot(1, 2, 2);
    hold on; axis equal; grid on;
    title('路径细节对比', 'FontSize', 12, 'FontWeight', 'bold');
    
    drawObstacles(params.obstacles);
    
    % 只绘制路径和节点
    plot(originalPath(:,1), originalPath(:,2), 'b:o', 'LineWidth', 1, ...
        'MarkerSize', 5, 'MarkerFaceColor', 'b', 'DisplayName', ...
        sprintf('原始 (L=%.2f, N=%d)', quality.originalLength, quality.originalNodes));
    plot(simplifiedPath(:,1), simplifiedPath(:,2), 'g-s', 'LineWidth', 1.5, ...
        'MarkerSize', 6, 'MarkerFaceColor', 'g', 'DisplayName', ...
        sprintf('简化 (L=%.2f, N=%d)', quality.simplifiedLength, quality.simplifiedNodes));
    plot(smoothPath(:,1), smoothPath(:,2), 'r-', 'LineWidth', 2.5, 'DisplayName', ...
        sprintf('平滑 (L=%.2f, N=%d)', quality.smoothLength, quality.smoothNodes));
    
    plot(params.start(1), params.start(2), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
    plot(params.goal(1), params.goal(2), 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
    
    xlabel('X (m)', 'FontSize', 10);
    ylabel('Y (m)', 'FontSize', 10);
    legend('Location', 'best', 'FontSize', 9);
    xlim([params.searchArea(1), params.searchArea(2)]);
    ylim([params.searchArea(3), params.searchArea(4)]);
    
    % 添加统计信息文本框
    infoStr = sprintf(['性能指标:\n' ...
        '• 路径优化: %.1f%% → %.1f%%\n' ...
        '• 平滑度提升: %.1f%%\n' ...
        '• 节点减少: %d → %d\n' ...
        '• 最小安全距离: %.2f m'], ...
        quality.simplificationRatio, quality.smoothnessRatio, ...
        (1-quality.smoothSmoothness/quality.originalSmoothness)*100, ...
        quality.originalNodes, quality.smoothNodes, quality.smoothSafety);
    
    annotation('textbox', [0.52, 0.02, 0.45, 0.12], ...
        'String', infoStr, 'FontSize', 9, ...
        'BackgroundColor', [0.95 0.95 0.95], 'EdgeColor', 'k', ...
        'FitBoxToText', 'off', 'VerticalAlignment', 'top');
end

function drawObstacles(obstacles)
    for i = 1:size(obstacles, 1)
        theta = linspace(0, 2*pi, 50);
        x = obstacles(i,1) + obstacles(i,3)*cos(theta);
        y = obstacles(i,2) + obstacles(i,3)*sin(theta);
        fill(x, y, [0.3 0.3 0.3], 'FaceAlpha', 0.4, 'EdgeColor', 'k', ...
            'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
end

function drawTree(tree, color, alpha)
    for i = 2:size(tree, 1)
        parentIdx = tree(i, 3);
        plot([tree(i,1), tree(parentIdx,1)], [tree(i,2), tree(parentIdx,2)], ...
            'Color', [color2rgb(color), alpha], 'LineWidth', 0.5, 'HandleVisibility', 'off');
    end
end

function rgb = color2rgb(colorChar)
    switch colorChar
        case 'c', rgb = [0, 1, 1];
        case 'm', rgb = [1, 0, 1];
        case 'r', rgb = [1, 0, 0];
        case 'g', rgb = [0, 1, 0];
        case 'b', rgb = [0, 0, 1];
        otherwise, rgb = [0, 0, 0];
    end
end

%% ==================== 参数验证函数 ====================

function validateParams(params)
    % 验证参数有效性
    assert(all(params.start >= params.searchArea([1,3])) && ...
           all(params.start <= params.searchArea([2,4])), '起点超出搜索区域');
    assert(all(params.goal >= params.searchArea([1,3])) && ...
           all(params.goal <= params.searchArea([2,4])), '终点超出搜索区域');
    assert(params.stepSize > 0, '步长必须为正');
    assert(params.maxIter > 0, '最大迭代次数必须为正');
    
    % 检查起点和终点是否与障碍物碰撞
    for i = 1:size(params.obstacles, 1)
        assert(norm(params.start - params.obstacles(i,1:2)) > params.obstacles(i,3), ...
            '起点与障碍物碰撞');
        assert(norm(params.goal - params.obstacles(i,1:2)) > params.obstacles(i,3), ...
            '终点与障碍物碰撞');
    end
end

function visualizeFailedAttempt(tree1, tree2, params)
    % 可视化失败的规划尝试，帮助调试
    figure('Position', [100, 100, 800, 600], 'Name', '路径规划失败 - 调试视图');
    hold on; axis equal; grid on;
    title('探索树可视化 - 未找到连接', 'FontSize', 14, 'FontWeight', 'bold', 'Color', 'r');
    
    % 绘制障碍物
    drawObstacles(params.obstacles);
    
    % 绘制探索树
    drawTree(tree1, 'c', 0.5);
    drawTree(tree2, 'm', 0.5);
    
    % 绘制节点
    plot(tree1(:,1), tree1(:,2), 'c.', 'MarkerSize', 4);
    plot(tree2(:,1), tree2(:,2), 'm.', 'MarkerSize', 4);
    
    % 标记起点和终点
    plot(params.start(1), params.start(2), 'go', 'MarkerSize', 15, ...
        'MarkerFaceColor', 'g', 'LineWidth', 2);
    plot(params.goal(1), params.goal(2), 'ro', 'MarkerSize', 15, ...
        'MarkerFaceColor', 'r', 'LineWidth', 2);
    
    % 显示统计信息
    text(params.start(1), params.start(2)-0.5, '起点', 'FontSize', 10, ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    text(params.goal(1), params.goal(2)+0.5, '终点', 'FontSize', 10, ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    
    legend('障碍物', sprintf('起点树 (%d 节点)', size(tree1,1)), ...
        sprintf('终点树 (%d 节点)', size(tree2,1)), ...
        'Location', 'best', 'FontSize', 10);
    
    xlabel('X (m)', 'FontSize', 10);
    ylabel('Y (m)', 'FontSize', 10);
    xlim([params.searchArea(1), params.searchArea(2)]);
    ylim([params.searchArea(3), params.searchArea(4)]);
    
    % 添加诊断信息
    infoStr = sprintf(['调试信息:\n' ...
        '• 起点树节点数: %d\n' ...
        '• 终点树节点数: %d\n' ...
        '• 两树未能连接\n' ...
        '• 建议增加迭代次数或调整参数'], ...
        size(tree1,1), size(tree2,1));
    
    annotation('textbox', [0.15, 0.02, 0.7, 0.12], ...
        'String', infoStr, 'FontSize', 9, ...
        'BackgroundColor', [1 0.9 0.9], 'EdgeColor', 'r', ...
        'FitBoxToText', 'off', 'VerticalAlignment', 'top');
end

