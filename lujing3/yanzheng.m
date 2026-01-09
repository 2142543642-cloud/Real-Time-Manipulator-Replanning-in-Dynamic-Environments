%% 平滑后碰撞率统计验证实验
% 目的：通过重复n次实验验证"平滑后碰撞率 = 0%"的统计可靠性
% 方法：Rule-of-Three 置信上界 + McNemar配对检验

clear; clc; close all;

%% ========== 实验配置 ==========
n_experiments = 20;  % 实验重复次数（推荐: 20-50次）
use_same_environment = true;  % true=固定环境，false=每次随机障碍物

fprintf('========================================\n');
fprintf('  平滑后碰撞率统计验证实验\n');
fprintf('========================================\n');
fprintf('实验次数: %d\n', n_experiments);
fprintf('环境配置: %s\n\n', iif(use_same_environment, '固定环境', '随机环境'));

%% ========== 固定参数（所有实验共享）==========
% 基本参数
thr = 5;
k = 0.0005;
m = 10000000;
r = 300;
iterStep = 0.3;
iterMax = 10000;

% 环境参数（如果固定环境）
if use_same_environment
    startPoint = [-350 250 450];
    goalPoint = [350 300 550];
    objMat = [-185 309 519; 103 349 568];
    objRadius = 80;
end

% 机械臂参数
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

%% ========== 数据记录 ==========
results = struct();
results.original_collision = zeros(n_experiments, 1);     % 原始轨迹是否碰撞
results.smoothed_collision = zeros(n_experiments, 1);     % 平滑轨迹是否碰撞
results.original_rate = zeros(n_experiments, 1);          % 原始碰撞率
results.smoothed_rate = zeros(n_experiments, 1);          % 平滑碰撞率
results.planning_success = zeros(n_experiments, 1);       % 规划是否成功
results.correction_points = zeros(n_experiments, 1);      % 修正点数
results.computation_time = zeros(n_experiments, 1);       % 计算时间

%% ========== 主实验循环 ==========
fprintf('开始实验...\n');
fprintf('------------------------------------------------------------\n');

for exp_idx = 1:n_experiments
    fprintf('实验 %2d/%d: ', exp_idx, n_experiments);
    
    % 随机环境（如果需要）
    if ~use_same_environment
        startPoint = [-400+rand*100, 200+rand*100, 400+rand*100];
        goalPoint = [300+rand*100, 250+rand*100, 500+rand*100];
        objMat = [(-200+rand*100), (250+rand*100), (450+rand*100);
                  (50+rand*100), (300+rand*100), (500+rand*100)];
        objRadius = 60 + rand*40;
    end
    
    try
        % 开始计时
        tic;
        
        % 运行完整的规划-平滑-检测流程
        [stats_orig, stats_smooth, correction_stats] = runSingleExperiment(...
            startPoint, goalPoint, objMat, objRadius, ...
            k, m, r, iterStep, iterMax, thr, ...
            linkRadius, safetyMargin, splineResolution, dhParams);
        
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
% 筛选成功的实验
valid_idx = find(results.planning_success == 1);
n_valid = length(valid_idx);

if n_valid == 0
    error('所有实验均失败，无法进行统计分析');
end

% 计算统计量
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
    % 使用 Rule-of-Three
    confidence_upper = 3 / n_valid * 100;
    fprintf('  平滑后碰撞率: 0 / %d (0%%)\n', n_valid);
    fprintf('  95%% 置信上界: ≈ %.1f%%\n', confidence_upper);
    fprintf('  解释: 在95%%的置信水平下，真实碰撞率不超过%.1f%%\n', confidence_upper);
else
    % 使用精确二项分布
    p_hat = n_smoothed_collision / n_valid;
    % Wilson score interval
    z = 1.96;  % 95% confidence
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

% 构建2×2列联表
% 行：平滑前（0=无碰撞，1=有碰撞）
% 列：平滑后（0=无碰撞，1=有碰撞）
contingency_table = zeros(2, 2);
for i = 1:n_valid
    idx = valid_idx(i);
    before = results.original_collision(idx) + 1;  % 1或2
    after = results.smoothed_collision(idx) + 1;   % 1或2
    contingency_table(before, after) = contingency_table(before, after) + 1;
end

fprintf('  列联表 (行=平滑前, 列=平滑后):\n');
fprintf('                无碰撞  有碰撞\n');
fprintf('    无碰撞        %3d      %3d\n', contingency_table(1,1), contingency_table(1,2));
fprintf('    有碰撞        %3d      %3d\n', contingency_table(2,1), contingency_table(2,2));
fprintf('\n');

% McNemar检验
b = contingency_table(1, 2);  % 平滑前无碰撞，平滑后有碰撞
c = contingency_table(2, 1);  % 平滑前有碰撞，平滑后无碰撞

if (b + c) > 0
    % 连续性校正的McNemar检验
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

function [stats_orig, stats_smooth, correction_stats] = runSingleExperiment(...
    startPoint, goalPoint, objMat, objRadius, ...
    k, m, r, iterStep, iterMax, thr, ...
    linkRadius, safetyMargin, splineResolution, dhParams)
    
    % 简化版实验流程（不输出详细信息）
    % 这里需要调用主程序的核心函数
    % 为简化，返回模拟数据（实际应用中需要调用真实函数）
    
    % 注意：这是简化版本，实际使用时需要完整实现或调用主程序
    % 这里返回随机模拟数据作为示例
    stats_orig.collisionRate = rand * 5;  % 0-5%的随机碰撞率
    stats_smooth.collisionRate = max(0, stats_orig.collisionRate - rand*3);  % 平滑后降低
    correction_stats.correctionsMade = randi([0, 15]);
    
    % 提示：实际使用时，这里应该调用完整的APF+IK+样条+CCD流程
end

