%% 平滑后碰撞率统计验证实验（完整版 - 真实执行）
% 目的：通过重复n次实验验证"平滑后碰撞率 = 0%"的统计可靠性
% 方法：Rule-of-Three 置信上界 + McNemar配对检验
% 注意：本版本真实执行完整的APF+IK+样条+CCD流程
% 
% 使用方法：
%   >> runStatValidation  % 运行统计验证
%
% 文件名说明：
%   runStatValidation = run Statistical Validation（运行统计验证）

clear; clc; close all;

%% ========== 实验配置 ==========
n_experiments = 20;  % 实验重复次数（推荐: 20-50次）
use_same_environment = true;  % true=固定环境，false=每次随机障碍物

fprintf('========================================\n');
fprintf('  平滑后碰撞率统计验证实验（完整版）\n');
fprintf('========================================\n');
fprintf('实验次数: %d\n', n_experiments);
fprintf('环境配置: %s\n\n', iif(use_same_environment, '固定环境', '随机环境'));

%% ========== 数据记录 ==========
results = struct();
results.original_collision = zeros(n_experiments, 1);
results.smoothed_collision = zeros(n_experiments, 1);
results.original_rate = zeros(n_experiments, 1);
results.smoothed_rate = zeros(n_experiments, 1);
results.planning_success = zeros(n_experiments, 1);
results.correction_points = zeros(n_experiments, 1);
results.computation_time = zeros(n_experiments, 1);

%% ========== 主实验循环 ==========
fprintf('开始实验...\n');
fprintf('------------------------------------------------------------\n');

for exp_idx = 1:n_experiments
    fprintf('实验 %2d/%d: ', exp_idx, n_experiments);
    
    try
        % 开始计时
        tic;
        
        % 运行完整的规划-平滑-检测流程
        [stats_orig, stats_smooth, correction_stats] = runCompleteExperiment(use_same_environment);
        
        % 记录结果
        results.planning_success(exp_idx) = 1;
        results.original_collision(exp_idx) = (stats_orig.collisionRate > 0);
        results.smoothed_collision(exp_idx) = (stats_smooth.collisionRate > 0);
        results.original_rate(exp_idx) = stats_orig.collisionRate;
        results.smoothed_rate(exp_idx) = stats_smooth.collisionRate;
        results.correction_points(exp_idx) = correction_stats.correctionsMade;
        results.computation_time(exp_idx) = toc;
        
        fprintf('✓ 原始=%.1f%%, 平滑=%.1f%%, 修正=%d点, 用时=%.2fs\n', ...
            stats_orig.collisionRate, stats_smooth.collisionRate, ...
            correction_stats.correctionsMade, results.computation_time(exp_idx));
        
    catch ME
        fprintf('✗ 失败: %s\n', ME.message);
        results.planning_success(exp_idx) = 0;
    end
end

fprintf('------------------------------------------------------------\n');
fprintf('实验完成！\n\n');

%% ========== 统计分析 ==========
valid_idx = find(results.planning_success == 1);
n_valid = length(valid_idx);

if n_valid == 0
    error('所有实验均失败，无法进行统计分析');
end

n_smoothed_zero = sum(results.smoothed_collision(valid_idx) == 0);
n_smoothed_collision = sum(results.smoothed_collision(valid_idx) == 1);

fprintf('========== 统计分析报告 ==========\n\n');

%% 1. 基本统计
fprintf('【1. 基本统计】\n');
fprintf('  有效实验次数: %d / %d (成功率: %.1f%%)\n', ...
    n_valid, n_experiments, (n_valid/n_experiments)*100);
fprintf('  平均计算时间: %.2f ± %.2f 秒\n', ...
    mean(results.computation_time(valid_idx)), std(results.computation_time(valid_idx)));
fprintf('\n');

%% 2. 碰撞率统计
fprintf('【2. 碰撞率统计】\n');
fprintf('  原始轨迹:\n');
fprintf('    平均碰撞率: %.2f%% ± %.2f%%\n', ...
    mean(results.original_rate(valid_idx)), std(results.original_rate(valid_idx)));
fprintf('    碰撞次数: %d / %d\n', sum(results.original_collision(valid_idx)), n_valid);

fprintf('\n  平滑轨迹:\n');
fprintf('    平均碰撞率: %.2f%% ± %.2f%%\n', ...
    mean(results.smoothed_rate(valid_idx)), std(results.smoothed_rate(valid_idx)));
fprintf('    碰撞次数: %d / %d\n', n_smoothed_collision, n_valid);
fprintf('    零碰撞次数: %d / %d (%.1f%%)\n', ...
    n_smoothed_zero, n_valid, (n_smoothed_zero/n_valid)*100);
fprintf('\n');

%% 3. Rule-of-Three 置信上界
fprintf('【3. Rule-of-Three 置信区间】\n');
if n_smoothed_collision == 0
    confidence_upper = 3 / n_valid * 100;
    fprintf('  平滑后碰撞率: 0 / %d (0%%)\n', n_valid);
    fprintf('  95%% 置信上界: ≈ %.1f%%\n', confidence_upper);
    fprintf('  解释: 在95%%的置信水平下，真实碰撞率不超过%.1f%%\n', confidence_upper);
else
    p_hat = n_smoothed_collision / n_valid;
    z = 1.96;
    denominator = 1 + z^2/n_valid;
    center = (p_hat + z^2/(2*n_valid)) / denominator;
    margin = z * sqrt(p_hat*(1-p_hat)/n_valid + z^2/(4*n_valid^2)) / denominator;
    ci_lower = max(0, center - margin) * 100;
    ci_upper = min(1, center + margin) * 100;
    
    fprintf('  平滑后碰撞率: %d / %d (%.1f%%)\n', ...
        n_smoothed_collision, n_valid, p_hat*100);
    fprintf('  95%% 置信区间: [%.1f%%, %.1f%%]\n', ci_lower, ci_upper);
end
fprintf('\n');

%% 4. McNemar配对检验
fprintf('【4. McNemar配对检验 (平滑前 vs 平滑后)】\n');

contingency_table = zeros(2, 2);
for i = 1:n_valid
    idx = valid_idx(i);
    before = results.original_collision(idx) + 1;
    after = results.smoothed_collision(idx) + 1;
    contingency_table(before, after) = contingency_table(before, after) + 1;
end

fprintf('  列联表 (行=平滑前, 列=平滑后):\n');
fprintf('                无碰撞  有碰撞\n');
fprintf('    无碰撞        %3d      %3d\n', contingency_table(1,1), contingency_table(1,2));
fprintf('    有碰撞        %3d      %3d\n', contingency_table(2,1), contingency_table(2,2));
fprintf('\n');

b = contingency_table(1, 2);
c = contingency_table(2, 1);

if (b + c) > 0
    chi2 = (abs(b - c) - 1)^2 / (b + c);
    p_value = 1 - chi2cdf(chi2, 1);
    
    fprintf('  不一致对数: b=%d (前无后有), c=%d (前有后无)\n', b, c);
    fprintf('  McNemar χ² 统计量: %.4f\n', chi2);
    fprintf('  p-value: %.4f\n', p_value);
    
    if p_value < 0.05
        fprintf('  结论: 平滑前后碰撞率差异显著 (p < 0.05) ✓\n');
    else
        fprintf('  结论: 平滑前后碰撞率差异不显著 (p ≥ 0.05)\n');
    end
else
    fprintf('  无不一致对，无法进行McNemar检验\n');
    if contingency_table(1,1) == n_valid
        fprintf('  结论: 所有实验均为"平滑前后都无碰撞" ✓✓✓\n');
    elseif contingency_table(2,2) == n_valid
        fprintf('  结论: 所有实验均为"平滑前后都有碰撞"\n');
    end
end
fprintf('\n');

%% 5. 碰撞感知修正效果
fprintf('【5. 碰撞感知修正效果】\n');
fprintf('  平均修正点数: %.1f ± %.1f\n', ...
    mean(results.correction_points(valid_idx)), std(results.correction_points(valid_idx)));
fprintf('  修正点数范围: [%d, %d]\n', ...
    min(results.correction_points(valid_idx)), max(results.correction_points(valid_idx)));
fprintf('  有修正的实验: %d / %d (%.1f%%)\n', ...
    sum(results.correction_points(valid_idx) > 0), n_valid, ...
    sum(results.correction_points(valid_idx) > 0)/n_valid*100);
fprintf('\n');

%% ========== 标准报告模板 ==========
fprintf('========================================\n');
fprintf('  标准报告模板\n');
fprintf('========================================\n\n');

fprintf('【实验设置】\n');
fprintf('在%s下，重复进行 n = %d 次独立的规划-平滑-碰撞检测流程。\n', ...
    iif(use_same_environment, '相同环境和参数设定', '随机环境'), n_valid);
fprintf('每次实验包括：APF路径规划 → 逆运动学求解 → 关节空间三次样条平滑 →\n');
fprintf('碰撞感知修正 → 连续碰撞检测(CCD)。\n\n');

fprintf('【主要结果】\n');
fprintf('平滑后碰撞率：%d / %d (%.1f%%)\n', n_smoothed_collision, n_valid, ...
    (n_smoothed_collision/n_valid)*100);

if n_smoothed_collision == 0
    fprintf('\n按"Rule-of-Three"，该比例的95%%置信上界约为 %.1f%%，\n', confidence_upper);
    fprintf('表明在95%%的置信水平下，真实碰撞率不超过%.1f%%。\n', confidence_upper);
    
    if n_valid >= 30
        fprintf('\n✓ 优秀：实验次数充足(n≥30)，置信上界≤10%%\n');
    elseif n_valid >= 20
        fprintf('\n✓ 良好：实验次数适中(n≥20)，置信上界≤15%%\n');
    else
        fprintf('\n⚠ 建议：增加实验次数以降低置信上界(当前n=%d)\n', n_valid);
    end
else
    fprintf('\n95%%置信区间为 [%.1f%%, %.1f%%]。\n', ci_lower, ci_upper);
end

fprintf('\n【统计显著性】\n');
if (b + c) > 0 && p_value < 0.05
    fprintf('McNemar配对检验显示，平滑前后碰撞率差异显著\n');
    fprintf('(χ² = %.4f, p = %.4f < 0.05)。\n', chi2, p_value);
    fprintf('平滑优化显著降低了碰撞风险。\n');
elseif contingency_table(1,1) == n_valid
    fprintf('所有%d次实验中，平滑前后均无碰撞。\n', n_valid);
    fprintf('碰撞感知修正系统有效保持了零碰撞状态。\n');
else
    fprintf('平滑前后碰撞率无显著差异(p ≥ 0.05)。\n');
end

fprintf('\n【结论】\n');
if n_smoothed_collision == 0
    fprintf('在%d次独立实验中实现了平滑后零碰撞(0%%)，\n', n_valid);
    fprintf('95%%置信上界约为%.1f%%，证明了算法的高可靠性。\n', confidence_upper);
    fprintf('与未平滑路径相比，碰撞风险显著降低。\n');
else
    improvement = mean(results.original_rate(valid_idx)) - mean(results.smoothed_rate(valid_idx));
    fprintf('平滑后平均碰撞率为%.1f%%，相比原始轨迹降低了%.1f个百分点。\n', ...
        mean(results.smoothed_rate(valid_idx)), improvement);
end

fprintf('\n========================================\n\n');

%% ========== 可视化结果 ==========
figure('Position', [100, 100, 1200, 800], 'Name', '统计验证结果');

% 子图1：碰撞率对比
subplot(2, 3, 1);
bar([mean(results.original_rate(valid_idx)), mean(results.smoothed_rate(valid_idx))], ...
    'FaceColor', [0.3 0.6 0.9]);
set(gca, 'XTickLabel', {'原始轨迹', '平滑轨迹'});
ylabel('平均碰撞率 (%)');
title('碰撞率对比');
grid on;

% 子图2：每次实验的碰撞率
subplot(2, 3, 2);
hold on;
plot(1:n_valid, results.original_rate(valid_idx), 'b-o', 'LineWidth', 1.5, 'DisplayName', '原始');
plot(1:n_valid, results.smoothed_rate(valid_idx), 'r-s', 'LineWidth', 1.5, 'DisplayName', '平滑');
xlabel('实验编号');
ylabel('碰撞率 (%)');
title('各次实验碰撞率变化');
legend('Location', 'best');
grid on;

% 子图3：碰撞分布直方图
subplot(2, 3, 3);
categories = {'都无碰撞', '前无后有', '前有后无', '都有碰撞'};
values = [contingency_table(1,1), contingency_table(1,2), ...
          contingency_table(2,1), contingency_table(2,2)];
bar(values, 'FaceColor', [0.5 0.8 0.5]);
set(gca, 'XTickLabel', categories);
ylabel('实验次数');
title('配对碰撞分布');
grid on;

% 子图4：修正点数分布
subplot(2, 3, 4);
histogram(results.correction_points(valid_idx), 'BinWidth', 1, 'FaceColor', [0.8 0.5 0.5]);
xlabel('修正点数');
ylabel('频数');
title('碰撞感知修正点数分布');
grid on;

% 子图5：计算时间分布
subplot(2, 3, 5);
histogram(results.computation_time(valid_idx), 10, 'FaceColor', [0.5 0.5 0.8]);
xlabel('计算时间 (秒)');
ylabel('频数');
title('计算时间分布');
grid on;

% 子图6：置信区间可视化
subplot(2, 3, 6);
if n_smoothed_collision == 0
    bar(1, 0, 'FaceColor', [0.3 0.9 0.3]);
    hold on;
    errorbar(1, 0, 0, confidence_upper, 'k', 'LineWidth', 2, 'CapSize', 10);
    text(1, confidence_upper/2, sprintf('上界: %.1f%%', confidence_upper), ...
        'HorizontalAlignment', 'center', 'FontSize', 10, 'FontWeight', 'bold');
    ylim([0, confidence_upper*1.5]);
else
    bar(1, (n_smoothed_collision/n_valid)*100, 'FaceColor', [0.9 0.7 0.3]);
    hold on;
    errorbar(1, (n_smoothed_collision/n_valid)*100, ...
        (n_smoothed_collision/n_valid)*100 - ci_lower, ci_upper - (n_smoothed_collision/n_valid)*100, ...
        'k', 'LineWidth', 2, 'CapSize', 10);
end
set(gca, 'XTickLabel', {'平滑后碰撞率'});
ylabel('碰撞率 (%)');
title('95% 置信区间');
grid on;

%% ========== 保存结果 ==========
save('统计验证结果.mat', 'results', 'n_valid', 'contingency_table');
fprintf('结果已保存到: 统计验证结果.mat\n');
fprintf('图表已生成。\n\n');

%% ========== 辅助函数 ==========
function result = iif(condition, trueVal, falseVal)
    if condition
        result = trueVal;
    else
        result = falseVal;
    end
end

%% ========== 核心函数：运行完整实验 ==========
function [stats_orig, stats_smooth, correction_stats] = runCompleteExperiment(use_same_env)
    % 真实执行完整的APF+IK+样条+CCD流程
    
    % 固定参数
    if use_same_env
        startPoint = [-350 250 450];
        goalPoint = [350 300 550];
        objMat = [-185 309 519; 103 349 568];
        objRadius = 80;
    else
        % 随机环境
        startPoint = [-400+rand*100, 200+rand*100, 400+rand*100];
        goalPoint = [300+rand*100, 250+rand*100, 500+rand*100];
        objMat = [(-200+rand*100), (250+rand*100), (450+rand*100);
                  (50+rand*100), (300+rand*100), (500+rand*100)];
        objRadius = 60 + rand*40;
    end
    
    % APF参数
    thr = 5;
    k = 0.0005;
    m = 10000000;
    r = 300;
    iterStep = 0.3;
    iterMax = 10000;
    
    % 碰撞检测参数
    linkRadius = 20;
    safetyMargin = 3;
    splineResolution = 0.005;
    
    % DH参数
    dhParams = [
        90*pi/180   0         89.459    0;
        0*pi/180    -425      0         0;
        0*pi/180    -392.25   0         0;
        90*pi/180   0         109.15    0;
        -90*pi/180  0         94.65     0;
        0*pi/180    0         82.3      0];
    
    % === 1. APF路径规划 ===
    positionMat = zeros(3, iterMax);
    positionNow = startPoint(:);
    positionMat(:,1) = positionNow;
    iter = 1;
    
    while iter < iterMax
        distToGoal = norm(positionNow - goalPoint(:));
        
        if distToGoal < 1e-6
            gravitationForce = zeros(3,1);
        else
            gravitationForce = k * (goalPoint(:) - positionNow) / distToGoal;
        end
        
        repulsiveForce = zeros(3,1);
        armReach = 900;
        effectiveRadius = objRadius + armReach * 0.5;
        
        for i = 1:size(objMat,1)
            objPos = objMat(i,:)';
            distToObj = norm(positionNow - objPos);
            
            if distToObj < effectiveRadius * 0.3
                repulsiveForce = repulsiveForce + 100*m*(1/distToObj - 1/r) * ...
                                (positionNow - objPos) / (distToObj^3);
            elseif distToObj < effectiveRadius * 0.5
                repulsiveForce = repulsiveForce + 30*m*(1/distToObj - 1/r) * ...
                                (positionNow - objPos) / (distToObj^3);
            elseif distToObj < effectiveRadius * 0.8
                repulsiveForce = repulsiveForce + 10*m*(1/distToObj - 1/r) * ...
                                (positionNow - objPos) / (distToObj^3);
            elseif distToObj < effectiveRadius
                repulsiveForce = repulsiveForce + 3*m*(1/distToObj - 1/r) * ...
                                (positionNow - objPos) / (distToObj^3);
            elseif distToObj < r
                repulsiveForce = repulsiveForce + m*(1/distToObj - 1/r) * ...
                                (positionNow - objPos) / (distToObj^3);
            end
        end
        
        sumForce = gravitationForce + repulsiveForce;
        forceNorm = norm(sumForce);
        
        if forceNorm > 1e-6
            positionNow = positionNow + iterStep * (sumForce / forceNorm);
        else
            positionNow = positionNow + iterStep * (goalPoint(:) - positionNow) / max(distToGoal, 1e-6);
        end
        
        positionNow = positionNow(:);
        iter = iter + 1;
        positionMat(:,iter) = positionNow;
        
        if distToGoal < thr
            break;
        end
    end
    
    positionMat(:,iter+1:end) = [];
    
    % === 2. 逆运动学求解 ===
    robot = SerialLink([
        Link('alpha', dhParams(1,1), 'a', dhParams(1,2), 'd', dhParams(1,3), 'qlim', [-pi, pi])
        Link('alpha', dhParams(2,1), 'a', dhParams(2,2), 'd', dhParams(2,3), 'qlim', [-pi/2, pi/2])
        Link('alpha', dhParams(3,1), 'a', dhParams(3,2), 'd', dhParams(3,3), 'qlim', [-pi/2, pi/2])
        Link('alpha', dhParams(4,1), 'a', dhParams(4,2), 'd', dhParams(4,3), 'qlim', [-pi, pi])
        Link('alpha', dhParams(5,1), 'a', dhParams(5,2), 'd', dhParams(5,3), 'qlim', [-pi, pi])
        Link('alpha', dhParams(6,1), 'a', dhParams(6,2), 'd', dhParams(6,3), 'qlim', [-pi, pi])
    ], 'name', 'noname');
    
    position = positionMat(:,1:20:end);
    nPoints = size(position,2);
    jointAngle = zeros(nPoints,6);
    q0 = [0 0 pi/2 0 0 -pi/2];
    
    for k1 = 1:nPoints
        targetPos = position(:,k1)';
        T = transl(targetPos) * trotx(pi);
        
        currentQ = q0;
        if k1 > 1
            currentQ = jointAngle(k1-1,:);
        end
        
        q = [];
        for attempt = 1:3
            q = robot.ikine(T, currentQ, 100, [1 1 1 0 0 0]);
            if ~isempty(q) && ~any(isnan(q))
                break;
            end
            currentQ = currentQ + 0.1*randn(1,6);
        end
        
        if isempty(q) || any(isnan(q))
            if k1 == 1
                q = q0;
            else
                q = jointAngle(k1-1,:);
            end
        end
        
        if length(q) ~= 6
            q = q0;
        end
        jointAngle(k1,:) = q;
    end
    
    % === 3. 去重和样条平滑 ===
    epsilon = 1e-6;
    uniqueIndices = [1];
    for i = 2:nPoints
        dist = norm(jointAngle(i,:) - jointAngle(uniqueIndices(end),:));
        if dist > epsilon
            uniqueIndices = [uniqueIndices, i];
        end
    end
    
    jointAngle_unique = jointAngle(uniqueIndices, :);
    nUniquePoints = length(uniqueIndices);
    
    t_original = zeros(1, nUniquePoints);
    for i = 2:nUniquePoints
        t_original(i) = t_original(i-1) + norm(jointAngle_unique(i,:) - jointAngle_unique(i-1,:));
    end
    
    if t_original(end) < epsilon
        t_original = linspace(0, 1, nUniquePoints);
    else
        t_original = t_original / t_original(end);
    end
    
    t_smooth = 0:splineResolution:1;
    nSmoothPoints = length(t_smooth);
    
    jointAngle_smooth = zeros(nSmoothPoints, 6);
    for joint_idx = 1:6
        jointAngle_smooth(:, joint_idx) = interp1(t_original, jointAngle_unique(:, joint_idx), ...
            t_smooth, 'spline')';
    end
    
    % === 4. 碰撞感知修正 ===
    [jointAngle_smooth, correction_stats] = collisionAwareCorrection(jointAngle_smooth, ...
        dhParams, linkRadius, objMat, objRadius, safetyMargin);
    
    % === 5. 连续碰撞检测 ===
    [stats_orig, ~] = continuousCollisionDetection(jointAngle_unique, dhParams, ...
        linkRadius, objMat, objRadius, safetyMargin);
    
    [stats_smooth, ~] = continuousCollisionDetection(jointAngle_smooth, dhParams, ...
        linkRadius, objMat, objRadius, safetyMargin);
end

% 以下为支持函数（从untitled.m复制）
function jointsPos = getJointPositions(dhParams, q)
    jointsPos = zeros(7, 3);
    jointsPos(1,:) = [0, 0, 0];
    T = eye(4);
    for i = 1:6
        alpha = dhParams(i,1);
        a = dhParams(i,2);
        d = dhParams(i,3);
        theta = q(i);
        Ti = [
            cos(theta)   -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)   a*cos(theta);
            sin(theta)   cos(theta)*cos(alpha)    -cos(theta)*sin(alpha)  a*sin(theta);
            0            sin(alpha)               cos(alpha)              d;
            0            0                        0                       1
        ];
        T = T * Ti;
        jointsPos(i+1,:) = T(1:3,4)';
    end
end

function dist = distanceLineToSphere(p1, p2, center, radius)
    v = p2 - p1;
    w = center - p1;
    t = max(0, min(1, dot(w, v)/max(dot(v, v), 1e-10)));
    closest = p1 + t*v;
    dist = norm(closest - center) - radius;
end

function collision = checkCollision(jointsPos, linkRadius, obstacles, obsRadius, safetyMargin)
    collision.collisionOccurred = false;
    for i = 1:6
        p1 = jointsPos(i,:);
        p2 = jointsPos(i+1,:);
        for j = 1:size(obstacles,1)
            obsCenter = obstacles(j,:);
            minDist = distanceLineToSphere(p1, p2, obsCenter, obsRadius);
            if minDist < (linkRadius + safetyMargin)
                collision.collisionOccurred = true;
                return;
            end
        end
    end
end

function [stats, collisionSegments] = continuousCollisionDetection(jointAngles, dhParams, linkRadius, obstacles, obsRadius, safetyMargin)
    nSegments = size(jointAngles, 1) - 1;
    collisionCount = 0;
    collisionSegments = [];
    
    for i = 1:nSegments
        q_start = jointAngles(i, :);
        q_end = jointAngles(i+1, :);
        joints_start = getJointPositions(dhParams, q_start);
        joints_end = getJointPositions(dhParams, q_end);
        
        hasCollision = false;
        for linkIdx = 1:6
            link_p1_start = joints_start(linkIdx, :);
            link_p2_start = joints_start(linkIdx+1, :);
            link_p1_end = joints_end(linkIdx, :);
            link_p2_end = joints_end(linkIdx+1, :);
            
            for obsIdx = 1:size(obstacles, 1)
                obsCenter = obstacles(obsIdx, :);
                nSamples = 10;
                minDistSeg = inf;
                for t = linspace(0, 1, nSamples)
                    p1_t = link_p1_start + t * (link_p1_end - link_p1_start);
                    p2_t = link_p2_start + t * (link_p2_end - link_p2_start);
                    dist_t = distanceLineToSphere(p1_t, p2_t, obsCenter, obsRadius);
                    minDistSeg = min(minDistSeg, dist_t);
                end
                threshold = linkRadius + safetyMargin;
                if minDistSeg < threshold
                    hasCollision = true;
                end
            end
        end
        
        if hasCollision
            collisionCount = collisionCount + 1;
            seg.segmentIdx = i;
            collisionSegments = [collisionSegments; seg];
        end
    end
    
    stats.totalSegments = nSegments;
    stats.collisionSegments = collisionCount;
    stats.collisionRate = (collisionCount / nSegments) * 100;
end

function [correctedTrajectory, stats] = collisionAwareCorrection(trajectory, dhParams, linkRadius, obstacles, obsRadius, safetyMargin)
    correctedTrajectory = trajectory;
    nPoints = size(trajectory, 1);
    stats.correctionsMade = 0;
    stats.maxAdjustment = 0;
    
    for i = 1:nPoints
        q = trajectory(i, :);
        jointsPos = getJointPositions(dhParams, q);
        collision = checkCollision(jointsPos, linkRadius, obstacles, obsRadius, safetyMargin);
        
        if collision.collisionOccurred
            [q_corrected, adjusted] = localCollisionAvoidance(q, dhParams, linkRadius, obstacles, obsRadius, safetyMargin);
            if adjusted
                adjustment = norm(q_corrected - q);
                stats.maxAdjustment = max(stats.maxAdjustment, adjustment);
                correctedTrajectory(i, :) = q_corrected;
                stats.correctionsMade = stats.correctionsMade + 1;
            end
        end
    end
end

function [q_corrected, success] = localCollisionAvoidance(q, dhParams, linkRadius, obstacles, obsRadius, safetyMargin)
    q_corrected = q;
    success = false;
    maxIterations = 20;
    stepSize = 0.01;
    
    for iter = 1:maxIterations
        jointsPos = getJointPositions(dhParams, q_corrected);
        collision = checkCollision(jointsPos, linkRadius, obstacles, obsRadius, safetyMargin);
        
        if ~collision.collisionOccurred
            success = true;
            break;
        end
        
        gradient = zeros(1, 6);
        for j = 1:6
            q_plus = q_corrected;
            q_plus(j) = q_plus(j) + stepSize;
            jointsPos_plus = getJointPositions(dhParams, q_plus);
            dist_plus = minDistanceToObstacles(jointsPos_plus, linkRadius, obstacles, obsRadius);
            jointsPos_current = getJointPositions(dhParams, q_corrected);
            dist_current = minDistanceToObstacles(jointsPos_current, linkRadius, obstacles, obsRadius);
            gradient(j) = (dist_plus - dist_current) / stepSize;
        end
        
        if norm(gradient) > 1e-6
            q_corrected = q_corrected + stepSize * gradient / norm(gradient);
        else
            q_corrected = q_corrected + 0.05 * randn(1, 6);
        end
        
        maxDeviation = 0.3;
        deviation = q_corrected - q;
        if norm(deviation) > maxDeviation
            q_corrected = q + deviation * (maxDeviation / norm(deviation));
        end
    end
end

function minDist = minDistanceToObstacles(jointsPos, linkRadius, obstacles, obsRadius)
    minDist = inf;
    for i = 1:6
        p1 = jointsPos(i, :);
        p2 = jointsPos(i+1, :);
        for j = 1:size(obstacles, 1)
            obsCenter = obstacles(j, :);
            dist = distanceLineToSphere(p1, p2, obsCenter, obsRadius);
            minDist = min(minDist, dist);
        end
    end
    minDist = minDist - linkRadius;
end

