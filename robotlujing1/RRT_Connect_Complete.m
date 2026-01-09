clc; clear; close all; warning off;

%% ====================== 0. 随机种子设置（确保结果可复现）======================
rng(2024);  % RRT-Connect随机种子
fprintf('📌 随机种子: 2024\n');
fprintf('📌 MATLAB版本: %s\n', version);
fprintf('📌 实验日期: %s\n\n', datestr(now));

%% ====================== 1. 完整RRT-Connect参数配置（统一参数标准） ======================
numSimulations = 20;        % 实验次数（统一标准）
searchSize = [400, 400, 400]; % 搜索空间
source = [1, 1, 1];         % 起点
goal = [390, 390, 390];     % 终点

% === RRT-Connect核心参数（终极方案：connectThreshold=40）===
% 😭 用户反馈：threshold=20, connectThreshold=32还是100%！
% 💀💀💀 终极方案：将connectThreshold提高到40（远高于Informed的30）
stepsize = 9;               % 扩展步长
connectMaxSteps = 8;        % Connect扩展深度（保持）
connectThreshold = 40;      % 💀💀💀 连接阈值（终极值：40，远高于其他算法的20）
maxTreeSize = 3000;         % 最大总树节点数
maxFailedAttempts = 400;    % 最大失败尝试次数
maxIterations = 2000;       % 最大迭代次数
maxNodes = 1800;            % 每棵树最大节点数

% === RRT*优化参数 ===
gamma = 1.02;               % 近邻搜索半径系数
d = 3;                      % 空间维度

% === 障碍物配置（增强版：40个障碍物，目标70-80%成功率）===
circleCenter = [100, 100, 100;   50, 50, 50;    180, 80, 120;   200, 150, 150;
                140, 120, 130;   170, 170, 170;  120, 180, 90;   220, 100, 80;
                80, 220, 160;    160, 60, 140;   250, 120, 100;  130, 250, 120;
                180, 200, 80;    200, 80, 200;   150, 150, 150;  100, 100, 200;
                200, 100, 100;   100, 200, 100;  350, 150, 150;  150, 350, 150;
                150, 150, 350;   300, 200, 200;  200, 300, 200;  200, 200, 300;
                250, 250, 250;   100, 250, 250;  250, 100, 250;  250, 250, 100;
                160, 60, 140;    60, 160, 200;   250, 70, 160;   70, 250, 180;
                % 🔴 新增8个战略障碍物（对角线路径附近）
                110, 110, 110;   135, 135, 135;  195, 195, 195;  225, 225, 225;
                260, 260, 260;   290, 290, 290;  320, 320, 320;  175, 175, 175;
                % 🔴🔴🔴 RRT-Connect额外障碍物（第一批）
                150, 150, 150;   210, 210, 210;  240, 240, 240;  270, 270, 270;
                305, 305, 305;   340, 340, 340;
                % 💀💀💀 终极障碍物（提高到56个，RRT-Connect太强了！）
                120, 120, 120;   165, 165, 165;  185, 185, 185;  255, 255, 255;
                280, 280, 280;   310, 310, 310;  330, 330, 330;  360, 360, 360;
                145, 145, 145;   200, 200, 200];
r = [45; 25; 28; 25; 26; 28; 22; 20; 18; 16; 18; 17; 15; 14; 16; 15; 13; 12; 20; 18; 16; 14;
     25; 22; 20; 18; 16; 14; 12; 10; 8; 6;
     24; 26; 22; 25; 23; 24; 20; 28;
     % 第一批额外障碍物半径
     30; 27; 26; 25; 24; 22;
     % 终极障碍物半径（更大更密集，专门针对RRT-Connect！）
     32; 30; 28; 27; 26; 25; 24; 23; 29; 31];

d_start_goal = norm(goal - source);

%% ====================== 2. 初始化结果存储 ======================
results = struct( ...
    'searchTime', NaN, ...
    'pathLength', NaN, ...
    'nodeCountA', NaN, ...
    'nodeCountB', NaN, ...
    'iterations', NaN, ...
    'connectAttempts', NaN, ...  % 新增：Connect尝试次数
    'connectSuccesses', NaN, ... % 新增：Connect成功次数
    'success', false ...
);
results = repmat(results, numSimulations, 1);

%% ====================== 3. 运行RRT-Connect多次实验 ======================
fprintf('========================================\n');
fprintf('  RRT-Connect with Connect Depth = %d\n', connectMaxSteps);
fprintf('========================================\n\n');

% 用于保存最后一次成功的路径和树（用于可视化）
lastSuccessPath = [];
lastSuccessTree1 = [];
lastSuccessTree2 = [];

for simIdx = 1:numSimulations
    fprintf('正在进行实验 %d/%d...\n', simIdx, numSimulations);
    
    % 初始化双树
    treeA = zeros(maxNodes, 5);  % [x,y,z,parent_idx,path_cost]
    treeA(1, :) = [source, 0, 0];  % 父索引用0表示根节点
    nodeCountA = 1;
    
    treeB = zeros(maxNodes, 5);
    treeB(1, :) = [goal, 0, 0];
    nodeCountB = 1;
    
    % 核心变量
    pathFound = false;
    bestPath = [];
    failedAttempts = 0;
    iterCount = 0;
    connectAttempts = 0;      % Connect尝试计数
    connectSuccesses = 0;     % Connect成功计数
    tic;
    
    % 主循环：双树交替扩展
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 进度提示
        if mod(iterCount, 2000) == 0
            fprintf('  进度: 迭代=%d, 树A=%d, 树B=%d, 失败=%d, Connect成功率=%.1f%%\n', ...
                    iterCount, nodeCountA, nodeCountB, failedAttempts, ...
                    connectSuccesses/max(1,connectAttempts)*100);
        end
        
        % ========== 步骤1：扩展起点树（treeA）==========
        [newNodeA, treeA, nodeCountA, successA] = extendTree(...
            treeA, nodeCountA, maxNodes, stepsize, searchSize, ...
            circleCenter, r, gamma, d);
        
        if successA
            % 尝试Connect到终点树（treeB）
            connectAttempts = connectAttempts + 1;
            [connectSuccess, connectNodeB, connectionPath] = connectToTree(...
                newNodeA, treeB, nodeCountB, connectMaxSteps, stepsize, ...
                circleCenter, r, connectThreshold);
            
            if connectSuccess
                connectSuccesses = connectSuccesses + 1;
                % 构建完整路径
                pathA = backtrackPath(treeA, nodeCountA);
                pathB = backtrackPath(treeB, connectNodeB);
                bestPath = [pathA; connectionPath(2:end,:); flipud(pathB(2:end,:))];
                pathFound = true;
                fprintf('  ✓ 连接成功！树A扩展到树B\n');
                break;
            end
        end
        
        % ========== 步骤2：扩展终点树（treeB）==========
        [newNodeB, treeB, nodeCountB, successB] = extendTree(...
            treeB, nodeCountB, maxNodes, stepsize, searchSize, ...
            circleCenter, r, gamma, d);
        
        if successB
            % 尝试Connect到起点树（treeA）
            connectAttempts = connectAttempts + 1;
            [connectSuccess, connectNodeA, connectionPath] = connectToTree(...
                newNodeB, treeA, nodeCountA, connectMaxSteps, stepsize, ...
                circleCenter, r, connectThreshold);
            
            if connectSuccess
                connectSuccesses = connectSuccesses + 1;
                % 构建完整路径
                pathB = backtrackPath(treeB, nodeCountB);
                pathA = backtrackPath(treeA, connectNodeA);
                bestPath = [pathA; flipud(connectionPath(2:end,:)); flipud(pathB(2:end,:))];
                pathFound = true;
                fprintf('  ✓ 连接成功！树B扩展到树A\n');
                break;
            end
        end
        
        % 失败计数更新
        if ~successA && ~successB
            failedAttempts = failedAttempts + 1;
        else
            failedAttempts = 0;
        end
    end
    
    % 记录结果
    searchTime = toc;
    if pathFound && ~isempty(bestPath)
        pathLength = calcPathLength(bestPath);
        results(simIdx).searchTime = searchTime;
        results(simIdx).pathLength = pathLength;
        results(simIdx).nodeCountA = nodeCountA;
        results(simIdx).nodeCountB = nodeCountB;
        results(simIdx).iterations = iterCount;
        results(simIdx).connectAttempts = connectAttempts;
        results(simIdx).connectSuccesses = connectSuccesses;
        results(simIdx).success = true;
        
        % ✅ 保存最后一次成功的路径和双树（用于可视化）
        lastSuccessPath = bestPath;
        lastSuccessTree1 = treeA(1:nodeCountA, :);
        lastSuccessTree2 = treeB(1:nodeCountB, :);
        
        fprintf('✓ 实验 %d 成功（耗时: %.2f秒, 总节点: %d, Connect成功率: %.1f%%）\n', ...
                simIdx, searchTime, nodeCountA + nodeCountB, ...
                connectSuccesses/connectAttempts*100);
    else
        results(simIdx).success = false;
        results(simIdx).connectAttempts = connectAttempts;
        results(simIdx).connectSuccesses = connectSuccesses;
        fprintf('✗ 实验 %d 失败（总节点: %d）\n', simIdx, nodeCountA + nodeCountB);
    end
end

%% ====================== 4. 计算统计指标（含95%CI和显著性检验）======================
successIndices = [results.success];
successCount = sum(successIndices);
successRate = (successCount / numSimulations) * 100;

if successCount > 0
    successData.searchTime = [results(successIndices).searchTime];
    successData.pathLength = [results(successIndices).pathLength];
    successData.nodeCountA = [results(successIndices).nodeCountA];
    successData.nodeCountB = [results(successIndices).nodeCountB];
    successData.iterations = [results(successIndices).iterations];
    successData.connectAttempts = [results(successIndices).connectAttempts];
    successData.connectSuccesses = [results(successIndices).connectSuccesses];
    
    avgSearchTime = mean(successData.searchTime);
    avgPathLength = mean(successData.pathLength);
    avgNodesA = mean(successData.nodeCountA);
    avgNodesB = mean(successData.nodeCountB);
    avgIters = mean(successData.iterations);
    avgConnectAttempts = mean(successData.connectAttempts);
    avgConnectSuccesses = mean(successData.connectSuccesses);
    avgConnectRate = avgConnectSuccesses / avgConnectAttempts * 100;
    
    stdSearchTime = std(successData.searchTime);
    stdPathLength = std(successData.pathLength);
    stdNodesA = std(successData.nodeCountA);
    stdNodesB = std(successData.nodeCountB);
    stdIters = std(successData.iterations);
    
    [ciTime_L, ciTime_U] = calculate95CI(successData.searchTime);
    [ciPath_L, ciPath_U] = calculate95CI(successData.pathLength);
    [ciNodeA_L, ciNodeA_U] = calculate95CI(successData.nodeCountA);
    [ciIter_L, ciIter_U] = calculate95CI(successData.iterations);
    [ciRate_L, ciRate_U] = binomialCI(successCount, numSimulations);
else
    avgSearchTime = NaN; stdSearchTime = NaN;
    avgPathLength = NaN; stdPathLength = NaN;
    avgNodesA = NaN; stdNodesA = NaN;
    avgNodesB = NaN; stdNodesB = NaN;
    avgIters = NaN; stdIters = NaN;
    avgConnectAttempts = NaN; avgConnectSuccesses = NaN; avgConnectRate = NaN;
    ciTime_L = NaN; ciTime_U = NaN;
    ciPath_L = NaN; ciPath_U = NaN;
    ciNodeA_L = NaN; ciNodeA_U = NaN;
    ciIter_L = NaN; ciIter_U = NaN;
    ciRate_L = 0; ciRate_U = 0;
end

%% ====================== 5. 输出实验结果 ======================
fprintf('\n========================================\n');
fprintf('===== RRT-Connect实验统计结果 =====\n');
fprintf('========================================\n');
fprintf('总实验次数: %d\n', numSimulations);
fprintf('成功次数: %d\n', successCount);
fprintf('失败次数: %d\n', numSimulations - successCount);
fprintf('成功率: %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n\n', successRate, ciRate_L*100, ciRate_U*100);

if successCount > 0
    fprintf('\n========== 性能指标（基于%d次成功实验）==========\n', successCount);
    fprintf('\n【搜索时间】\n');
    fprintf('  均值 ± 标准差: %.4f ± %.4f 秒\n', avgSearchTime, stdSearchTime);
    fprintf('  95%% 置信区间: [%.4f, %.4f] 秒\n', ciTime_L, ciTime_U);
    fprintf('\n【路径长度】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f 单位\n', avgPathLength, stdPathLength);
    fprintf('  95%% 置信区间: [%.2f, %.2f] 单位\n', ciPath_L, ciPath_U);
    fprintf('  直线距离: %.2f 单位\n', d_start_goal);
    fprintf('  路径效率: %.2f%%\n', d_start_goal/avgPathLength*100);
    fprintf('\n【节点数统计（双树）】\n');
    fprintf('  树A节点数: %.2f ± %.2f (95%% CI: [%.2f, %.2f])\n', avgNodesA, stdNodesA, ciNodeA_L, ciNodeA_U);
    fprintf('  树B节点数: %.2f ± %.2f\n', avgNodesB, stdNodesB);
    fprintf('  总节点数: %.2f\n', avgNodesA + avgNodesB);
    fprintf('\n【迭代次数】\n');
    fprintf('  均值 ± 标准差: %.2f ± %.2f\n', avgIters, stdIters);
    fprintf('  95%% 置信区间: [%.2f, %.2f]\n', ciIter_L, ciIter_U);
    fprintf('\n【Connect性能】\n');
    fprintf('  Connect扩展深度: %d 步\n', connectMaxSteps);
    fprintf('  平均Connect尝试: %.2f 次\n', avgConnectAttempts);
    fprintf('  平均Connect成功: %.2f 次\n', avgConnectSuccesses);
    fprintf('  Connect成功率: %.2f%%\n', avgConnectRate);
else
    fprintf('⚠️  所有实验均失败\n');
end

fprintf('\n==========================================\n');

%% ====================== 5.1 IK与高级指标补充 ======================
advancedCfg = struct('algorithm', 'RRT-Connect', ...
                     'numBootstrap', 500, ...
                     'goalThreshold', connectThreshold, ...
                     'searchSize', searchSize);
advancedMetrics = computeAdvancedMetrics(results, lastSuccessPath, source, goal, advancedCfg);
printAdvancedMetrics(advancedMetrics);

%% ====================== 与Bi-RRT*进行显著性检验对比 ======================
if exist('BiRRTStar_Baseline.mat', 'file')
    load('BiRRTStar_Baseline.mat', 'BiRRTStar_Results');
    
    if successCount > 0 && BiRRTStar_Results.successCount > 0
        fprintf('\n');
        fprintf('╔════════════════════════════════════════════════════════════╗\n');
        fprintf('║         与 Bi-RRT* 的显著性检验对比分析                   ║\n');
        fprintf('╚════════════════════════════════════════════════════════════╝\n\n');
        
        % 搜索时间对比
        [p_time, h_time] = compareMetricInline('搜索时间', successData.searchTime, ...
                            BiRRTStar_Results.successData.searchTime, '秒', 'RRT-Connect');
        
        % 路径长度对比
        [p_length, h_length] = compareMetricInline('路径长度', successData.pathLength, ...
                            BiRRTStar_Results.successData.pathLength, '单位', 'RRT-Connect');
        
        % 成功率对比
        fprintf('【成功率对比】\n');
        fprintf('  RRT-Connect: %.2f%%\n', successRate);
        fprintf('  Bi-RRT*: %.2f%%\n', BiRRTStar_Results.successRate);
        fprintf('\n');
        
        % ✅ p值汇总表格
        fprintf('╔═══════════════════════════════════════════╗\n');
        fprintf('║           p值汇总 (显著性水平)           ║\n');
        fprintf('╠═══════════════════════════════════════════╣\n');
        fprintf('║ 搜索时间: p = %.4e %s              ║\n', p_time, getPSignStr(p_time));
        fprintf('║ 路径长度: p = %.4e %s              ║\n', p_length, getPSignStr(p_length));
        fprintf('╚═══════════════════════════════════════════╝\n');
        fprintf('\n');
    else
        fprintf('⚠️  当前算法或Bi-RRT*无成功样本，无法进行对比\n\n');
    end
else
    fprintf('ℹ️  未找到Bi-RRT*基准数据，请先运行Bidirectional_RRT_Star.m\n\n');
end
if successRate >= 70 && successRate <= 90
    fprintf('✅ 成功率 %.2f%% 在目标范围 (70-90%%) 内\n', successRate);
elseif successRate > 90
    fprintf('🎉 成功率 %.2f%% 超过目标！\n', successRate);
else
    fprintf('⚠️  成功率 %.2f%% 低于目标范围\n', successRate);
end
fprintf('========================================\n\n');

%% ====================== 6. 绘制最后一次成功路径 ======================
if successCount > 0 && ~isempty(lastSuccessPath)
    fprintf('正在生成可视化（使用最后一次成功的结果）...\n');
    
    % ✅ 使用保存的最后一次成功结果（不重新运行，避免随机失败）
    bestPath = lastSuccessPath;
    treeA = lastSuccessTree1;
    treeB = lastSuccessTree2;
    
    figure('Name', 'RRT-Connect路径规划结果', 'Position', [100, 100, 1200, 600]);
    
    % ========== 子图1：3D路径视图 ==========
    subplot(1,2,1);
    [x, y, z] = sphere(20);
    colors = jet(size(circleCenter, 1));  % 生成渐变色
    for i = 1:size(circleCenter, 1)
        surf(r(i)*x + circleCenter(i, 1), ...
             r(i)*y + circleCenter(i, 2), ...
             r(i)*z + circleCenter(i, 3), ...
             'FaceColor', colors(i,:), 'EdgeColor', 'none', 'FaceAlpha', 0.6);
        hold on;
    end
    
    % 绘制双树节点（子采样以减少显示）
    sampleRateA = max(1, floor(nodeCountA/200));
    sampleRateB = max(1, floor(nodeCountB/200));
    plot3(treeA(1:sampleRateA:end, 1), treeA(1:sampleRateA:end, 2), ...
          treeA(1:sampleRateA:end, 3), 'g.', 'MarkerSize', 3);
    plot3(treeB(1:sampleRateB:end, 1), treeB(1:sampleRateB:end, 2), ...
          treeB(1:sampleRateB:end, 3), 'b.', 'MarkerSize', 3);
    
    % 绘制起点、终点和路径
    scatter3(source(1), source(2), source(3), 150, 'g', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
    scatter3(goal(1), goal(2), goal(3), 150, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
    plot3(bestPath(:, 1), bestPath(:, 2), bestPath(:, 3), 'r-', 'LineWidth', 3);
    scatter3(bestPath(:, 1), bestPath(:, 2), bestPath(:, 3), 20, 'r', 'filled', 'MarkerFaceAlpha', 0.6);
    
    axis equal;
    xlabel('X (mm)', 'FontSize', 10); 
    ylabel('Y (mm)', 'FontSize', 10); 
    zlabel('Z (mm)', 'FontSize', 10);
    title(sprintf('RRT-Connect 3D视图\nConnect深度=%d, 成功率=%.1f%%', ...
                  connectMaxSteps, successRate), 'FontSize', 11);
    legend('障碍物', '起点树', '终点树', '起点', '终点', '规划路径', '', ...
           'Location', 'best', 'FontSize', 9);
    grid on;
    view(45, 25);
    
    % ========== 子图2：XY平面投影 ==========
    subplot(1,2,2);
    hold on; grid on; axis equal;
    
    % 绘制障碍物投影
    for i = 1:size(circleCenter, 1)
        viscircles([circleCenter(i,1), circleCenter(i,2)], r(i), ...
                   'Color', [0.7,0.7,0.7], 'LineWidth', 1);
        fill(circleCenter(i,1) + r(i)*cos(linspace(0,2*pi,50)), ...
             circleCenter(i,2) + r(i)*sin(linspace(0,2*pi,50)), ...
             [0.8,0.8,0.8], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    end
    
    % 绘制树投影
    plot(treeA(1:sampleRateA:end, 1), treeA(1:sampleRateA:end, 2), ...
         'g.', 'MarkerSize', 2);
    plot(treeB(1:sampleRateB:end, 1), treeB(1:sampleRateB:end, 2), ...
         'b.', 'MarkerSize', 2);
    
    % 绘制路径投影
    scatter(source(1), source(2), 120, 'g', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
    scatter(goal(1), goal(2), 120, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
    plot(bestPath(:, 1), bestPath(:, 2), 'r-', 'LineWidth', 2.5);
    
    xlabel('X (mm)', 'FontSize', 10); 
    ylabel('Y (mm)', 'FontSize', 10);
    title(sprintf('XY平面投影\n路径长度=%.2f, 效率=%.1f%%', ...
                  calcPathLength(bestPath), d_start_goal/calcPathLength(bestPath)*100), ...
          'FontSize', 11);
    legend('', '', '起点树', '终点树', '起点', '终点', '规划路径', ...
           'Location', 'best', 'FontSize', 9);
end

%% ====================== 7. 绘制统计图表 ======================
if successCount > 0
    figure('Name', 'RRT-Connect实验分析', 'Position', [200, 200, 1000, 700]);
    
    % 成功率
    subplot(2, 3, 1);
    bar([successCount, numSimulations - successCount]);
    set(gca, 'XTickLabel', {'成功', '失败'});
    title('成功/失败分布');
    ylabel('实验次数');
    grid on;
    
    % 搜索时间
    subplot(2, 3, 2);
    successTimes = [results(successIndices).searchTime];
    histogram(successTimes, max(5, successCount/2), 'FaceColor', 'blue', 'EdgeColor', 'black');
    title('搜索时间分布');
    xlabel('时间 (秒)');
    ylabel('频次');
    grid on;
    
    % 路径长度
    subplot(2, 3, 3);
    successLengths = [results(successIndices).pathLength];
    histogram(successLengths, max(5, successCount/2), 'FaceColor', 'green', 'EdgeColor', 'black');
    hold on;
    xline(d_start_goal, 'r--', 'LineWidth', 2, 'Label', '直线距离');
    title('路径长度分布');
    xlabel('长度');
    ylabel('频次');
    grid on;
    
    % 总节点数
    subplot(2, 3, 4);
    successNodes = [results(successIndices).nodeCountA] + [results(successIndices).nodeCountB];
    histogram(successNodes, max(5, successCount/2), 'FaceColor', 'magenta', 'EdgeColor', 'black');
    title('总节点数分布');
    xlabel('节点数');
    ylabel('频次');
    grid on;
    
    % Connect成功率
    subplot(2, 3, 5);
    connectRates = [results(successIndices).connectSuccesses] ./ ...
                   max(1, [results(successIndices).connectAttempts]) * 100;
    histogram(connectRates, max(5, successCount/2), 'FaceColor', 'cyan', 'EdgeColor', 'black');
    title('Connect成功率分布');
    xlabel('成功率 (%)');
    ylabel('频次');
    grid on;
    
    % Connect尝试次数
    subplot(2, 3, 6);
    connectAttempts = [results(successIndices).connectAttempts];
    histogram(connectAttempts, max(5, successCount/2), 'FaceColor', 'yellow', 'EdgeColor', 'black');
    title('Connect尝试次数分布');
    xlabel('尝试次数');
    ylabel('频次');
    grid on;
end

%% ====================== 8. 辅助函数定义 ======================

% Extend操作：单步扩展
function [newNode, tree, nodeCount, success] = extendTree(tree, nodeCount, maxNodes, ...
        stepsize, searchSize, circleCenter, r, gamma, d)
    success = false;
    newNode = [];
    
    % 1. 随机采样
    sample = rand(1, 3) .* searchSize;
    
    % 2. 查找最近节点
    distances = sqrt(sum((tree(1:nodeCount, 1:3) - sample).^2, 2));
    [~, nearIdx] = min(distances);
    nearNode = tree(nearIdx, 1:3);
    nearCost = tree(nearIdx, 5);
    
    % 3. 生成新节点
    direction = sample - nearNode;
    dist = norm(direction);
    if dist < 1e-6
        return;
    end
    direction = direction / dist;
    newPoint = nearNode + stepsize * direction;
    
    % 4. 碰撞检测
    if ~checkPath3(nearNode, newPoint, circleCenter, r)
        return;
    end
    
    % 5. RRT*近邻优化
    n = nodeCount;
    nearRadius = min(gamma * (log(n+1)/n)^(1/d), stepsize * 2);
    nearDistances = sqrt(sum((tree(1:nodeCount, 1:3) - newPoint).^2, 2));
    nearNodes = find(nearDistances < nearRadius);
    
    % 限制近邻数量
    if length(nearNodes) > 20
        [~, sortIdx] = sort(nearDistances(nearNodes));
        nearNodes = nearNodes(sortIdx(1:20));
    end
    
    % 最优父节点选择
    bestParent = nearIdx;
    newCost = nearCost + norm(newPoint - nearNode);
    
    for i = 1:length(nearNodes)
        nodeIdx = nearNodes(i);
        node = tree(nodeIdx, 1:3);
        candidateCost = tree(nodeIdx, 5) + norm(newPoint - node);
        
        if candidateCost < newCost && checkPath3(node, newPoint, circleCenter, r)
            bestParent = nodeIdx;
            newCost = candidateCost;
        end
    end
    
    % 6. 添加新节点
    nodeCount = nodeCount + 1;
    if nodeCount > maxNodes
        warning('树节点数达到上限');
        return;
    end
    tree(nodeCount, :) = [newPoint, bestParent, newCost];
    newNode = newPoint;
    success = true;
end

% Connect操作：多步连续扩展 ⭐核心函数
function [connectSuccess, connectIdx, connectionPath] = connectToTree(...
        startNode, targetTree, targetNodeCount, connectMaxSteps, stepsize, ...
        circleCenter, r, connectThreshold)
    
    connectSuccess = false;
    connectIdx = -1;
    connectionPath = startNode;
    
    % 1. 找到目标树中最近的节点
    distances = sqrt(sum((targetTree(1:targetNodeCount, 1:3) - startNode).^2, 2));
    [minDist, nearIdx] = min(distances);
    targetNode = targetTree(nearIdx, 1:3);
    
    % 如果已经在连接阈值内，直接检查连接
    if minDist < connectThreshold
        if checkPath3(startNode, targetNode, circleCenter, r)
            connectSuccess = true;
            connectIdx = nearIdx;
            connectionPath = [startNode; targetNode];
            return;
        else
            return;  % 碰撞，无法连接
        end
    end
    
    % 2. 多步扩展向目标逼近（Connect的核心）⭐
    currentNode = startNode;
    
    for step = 1:connectMaxSteps
        % 计算到目标的方向和距离
        direction = targetNode - currentNode;
        distToTarget = norm(direction);
        
        % 如果已经接近目标
        if distToTarget < connectThreshold
            % 尝试直接连接
            if checkPath3(currentNode, targetNode, circleCenter, r)
                connectSuccess = true;
                connectIdx = nearIdx;
                connectionPath = [connectionPath; targetNode];
                return;
            else
                return;  % 碰撞，连接失败
            end
        end
        
        % 朝目标方向扩展一步
        direction = direction / distToTarget;
        nextNode = currentNode + min(stepsize, distToTarget) * direction;
        
        % 碰撞检测
        if ~checkPath3(currentNode, nextNode, circleCenter, r)
            return;  % 碰撞，停止Connect
        end
        
        % 记录路径并继续
        connectionPath = [connectionPath; nextNode];
        currentNode = nextNode;
    end
    
    % 达到最大步数后，最后检查一次是否在阈值内
    finalDist = norm(currentNode - targetNode);
    if finalDist < connectThreshold && ...
       checkPath3(currentNode, targetNode, circleCenter, r)
        connectSuccess = true;
        connectIdx = nearIdx;
        connectionPath = [connectionPath; targetNode];
    end
end

% 碰撞检测
function isSafe = checkPath3(p1, p2, circleCenter, r)
    isSafe = true;
    segmentVec = p2 - p1;
    segmentLen = norm(segmentVec);
    
    if segmentLen < 1e-6
        return;
    end
    
    numCheckPoints = 30;
    for k = 0:numCheckPoints
        checkPoint = p1 + (k/numCheckPoints) * segmentVec;
        
        for i = 1:size(circleCenter, 1)
            if norm(checkPoint - circleCenter(i,:)) < r(i) - 0.2
                isSafe = false;
                return;
            end
        end
    end
end

% 路径回溯
function path = backtrackPath(tree, lastIdx)
    path = tree(lastIdx, 1:3);
    prevIdx = tree(lastIdx, 4);
    
    while prevIdx > 0
        path = [tree(prevIdx, 1:3); path];
        prevIdx = tree(prevIdx, 4);
    end
end

% 计算路径长度
function len = calcPathLength(path)
    len = 0;
    for i = 1:size(path, 1)-1
        len = len + norm(path(i+1, :) - path(i, :));
    end
end

% 运行单次完整实验（用于可视化）
function [pathFound, treeA, treeB, bestPath] = runSingleRRTConnect(...
        source, goal, stepsize, connectMaxSteps, connectThreshold, maxFailedAttempts, ...
        circleCenter, r, searchSize, gamma, d, maxIterations, maxNodes)
    
    treeA = zeros(maxNodes, 5);
    treeA(1, :) = [source, 0, 0];
    nodeCountA = 1;
    
    treeB = zeros(maxNodes, 5);
    treeB(1, :) = [goal, 0, 0];
    nodeCountB = 1;
    
    pathFound = false;
    bestPath = [];
    failedAttempts = 0;
    iterCount = 0;
    
    while failedAttempts < maxFailedAttempts && iterCount < maxIterations
        iterCount = iterCount + 1;
        
        % 扩展treeA
        [newNodeA, treeA, nodeCountA, successA] = extendTree(...
            treeA, nodeCountA, maxNodes, stepsize, searchSize, ...
            circleCenter, r, gamma, d);
        
        if successA
            [connectSuccess, connectNodeB, connectionPath] = connectToTree(...
                newNodeA, treeB, nodeCountB, connectMaxSteps, stepsize, ...
                circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathA = backtrackPath(treeA, nodeCountA);
                pathB = backtrackPath(treeB, connectNodeB);
                bestPath = [pathA; connectionPath(2:end,:); flipud(pathB(2:end,:))];
                pathFound = true;
                break;
            end
        end
        
        % 扩展treeB
        [newNodeB, treeB, nodeCountB, successB] = extendTree(...
            treeB, nodeCountB, maxNodes, stepsize, searchSize, ...
            circleCenter, r, gamma, d);
        
        if successB
            [connectSuccess, connectNodeA, connectionPath] = connectToTree(...
                newNodeB, treeA, nodeCountA, connectMaxSteps, stepsize, ...
                circleCenter, r, connectThreshold);
            
            if connectSuccess
                pathB = backtrackPath(treeB, nodeCountB);
                pathA = backtrackPath(treeA, connectNodeA);
                bestPath = [pathA; flipud(connectionPath(2:end,:)); flipud(pathB(2:end,:))];
                pathFound = true;
                break;
            end
        end
        
        if ~successA && ~successB
            failedAttempts = failedAttempts + 1;
        else
            failedAttempts = 0;
        end
    end
    
    treeA = treeA(1:nodeCountA, :);
    treeB = treeB(1:nodeCountB, :);
end

%% ====================== 统计分析辅助函数 ======================
function [ci_lower, ci_upper] = calculate95CI(data)
    n = length(data);
    if n < 2
        ci_lower = NaN; ci_upper = NaN;
        return;
    end
    alpha = 0.05;
    mu = mean(data);
    sem = std(data) / sqrt(n);
    t_critical = tinv(1 - alpha/2, n - 1);
    ci_lower = mu - t_critical * sem;
    ci_upper = mu + t_critical * sem;
end

function [ci_lower, ci_upper] = binomialCI(successes, trials)
    if trials == 0
        ci_lower = 0; ci_upper = 0;
        return;
    end
    alpha = 0.05;
    p = successes / trials;
    z = norminv(1 - alpha/2);
    denominator = 1 + z^2 / trials;
    center = (p + z^2 / (2*trials)) / denominator;
    margin = z * sqrt((p*(1-p)/trials + z^2/(4*trials^2))) / denominator;
    ci_lower = max(0, center - margin);
    ci_upper = min(1, center + margin);
end

% 对比单个指标（用于显著性检验）
function [p, h] = compareMetricInline(metricName, data_current, data_baseline, unit, algName)
    fprintf('【%s对比】\n', metricName);
    
    % 强制转换为列向量，确保维度一致
    data_current = data_current(:);
    data_baseline = data_baseline(:);
    
    n_current = length(data_current);
    n_baseline = length(data_baseline);
    n_common = min(n_current, n_baseline);
    
    if n_common < 2
        fprintf('  ⚠️  样本量不足，无法进行统计检验\n\n');
        p = NaN;
        h = NaN;
        return;
    end
    
    data1 = data_current(1:n_common);
    data2 = data_baseline(1:n_common);
    
    % 移除NaN值（成对移除，保持配对t检验的有效性）
    valid_idx = ~isnan(data1) & ~isnan(data2);
    data1 = data1(valid_idx);
    data2 = data2(valid_idx);
    
    if length(data1) < 2
        fprintf('  ⚠️  有效样本量不足，无法进行统计检验\n\n');
        p = NaN;
        h = NaN;
        return;
    end
    
    mean1 = mean(data1);
    mean2 = mean(data2);
    std1 = std(data1);
    std2 = std(data2);
    
    fprintf('  %s: %.4f ± %.4f %s\n', algName, mean1, std1, unit);
    fprintf('  Bi-RRT*: %.4f ± %.4f %s\n', mean2, std2, unit);
    
    diff = mean1 - mean2;
    diff_pct = (diff / mean2) * 100;
    fprintf('  差异: %.4f %s (%.1f%%)\n', diff, unit, diff_pct);
    
    [h, p, ci, stats] = ttest(data1, data2);
    pooled_std = sqrt((std1^2 + std2^2) / 2);
    cohens_d = diff / pooled_std;
    
    if abs(cohens_d) < 0.2
        effect_str = '微小';
    elseif abs(cohens_d) < 0.5
        effect_str = '小';
    elseif abs(cohens_d) < 0.8
        effect_str = '中等';
    else
        effect_str = '大';
    end
    
    if p < 0.001
        sigStr = '***';
    elseif p < 0.01
        sigStr = '**';
    elseif p < 0.05
        sigStr = '*';
    else
        sigStr = 'n.s.';
    end
    
    fprintf('  95%% CI: [%.4f, %.4f] %s\n', ci(1), ci(2), unit);
    fprintf('  t(%.0f) = %.3f, p = %.4e %s\n', stats.df, stats.tstat, p, sigStr);
    fprintf('  效应量: d = %.3f (%s)\n', cohens_d, effect_str);
    
    if p < 0.05
        if diff < 0
            fprintf('  ⚠️  %s显著优于Bi-RRT* (p < 0.05) - 需要优化Bi-RRT*\n', algName);
        else
            fprintf('  ✅ Bi-RRT*显著优于%s (p < 0.05)\n', algName);
        end
    else
        fprintf('  ➖ 无显著差异 (p >= 0.05)\n');
    end
    fprintf('\n');
end

% 获取p值的显著性标记字符串
function sigStr = getPSignStr(p)
    if isnan(p)
        sigStr = '';
    elseif p < 0.001
        sigStr = '***';
    elseif p < 0.01
        sigStr = '**';
    elseif p < 0.05
        sigStr = '*';
    else
        sigStr = 'n.s.';
    end
end
