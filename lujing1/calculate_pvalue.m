%% 计算两组数据的p值
clc; clear;

fprintf('========== p值计算工具 ==========\n\n');

% 数据输入
mean1 = 358.9227;
std1 = 10.1777;
CI1 = [348.7450, 369.1004];

mean4 = 373.8848;
std4 = 72.8366;
CI4 = [301.0482, 446.7214];

% 假设样本量（根据你的代码设置）
n = 30;

fprintf('第1组数据：均值=%.4f, 标准差=%.4f, CI=[%.4f, %.4f]\n', mean1, std1, CI1(1), CI1(2));
fprintf('第4组数据：均值=%.4f, 标准差=%.4f, CI=[%.4f, %.4f]\n\n', mean4, std4, CI4(1), CI4(2));

%% 方法1：使用正态分布近似（当n较大时）
% 计算标准误差
se1 = std1 / sqrt(n);
se4 = std4 / sqrt(n);
se_diff = sqrt(se1^2 + se4^2);

% 计算z统计量
z = (mean1 - mean4) / se_diff;

% 计算双侧p值
p_value_z = 2 * (1 - normcdf(abs(z)));

fprintf('【方法1：正态分布近似】\n');
fprintf('  标准误差差值: %.4f\n', se_diff);
fprintf('  z统计量: %.4f\n', z);
fprintf('  p值: %.6f', p_value_z);
if p_value_z < 0.001
    fprintf(' ***\n');
elseif p_value_z < 0.01
    fprintf(' **\n');
elseif p_value_z < 0.05
    fprintf(' *\n');
else
    fprintf(' ns\n');
end

%% 方法2：使用t分布（更精确）
% 计算合并标准差（假设方差相等）
sp_pooled = sqrt(((n-1)*std1^2 + (n-1)*std4^2) / (n + n - 2));
se_pooled = sp_pooled * sqrt(1/n + 1/n);

% 计算t统计量
t_stat = (mean1 - mean4) / se_pooled;
df = n + n - 2;  % 自由度

% 计算双侧p值
p_value_t = 2 * tcdf(-abs(t_stat), df);

fprintf('\n【方法2：t检验（假设方差相等）】\n');
fprintf('  合并标准差: %.4f\n', sp_pooled);
fprintf('  t统计量: %.4f\n', t_stat);
fprintf('  自由度: %d\n', df);
fprintf('  p值: %.6f', p_value_t);
if p_value_t < 0.001
    fprintf(' ***\n');
elseif p_value_t < 0.01
    fprintf(' **\n');
elseif p_value_t < 0.05
    fprintf(' *\n');
else
    fprintf(' ns\n');
end

%% 方法3：Welch's t检验（不假设方差相等，推荐）
% 计算Welch's t统计量
t_welch = (mean1 - mean4) / sqrt(std1^2/n + std4^2/n);

% 计算Welch-Satterthwaite自由度
df_welch = (std1^2/n + std4^2/n)^2 / ((std1^2/n)^2/(n-1) + (std4^2/n)^2/(n-1));

% 计算双侧p值
p_value_welch = 2 * tcdf(-abs(t_welch), df_welch);

fprintf('\n【方法3：Welch t检验（不假设方差相等）- 推荐】\n');
fprintf('  Welch t统计量: %.4f\n', t_welch);
fprintf('  自由度: %.2f\n', df_welch);
fprintf('  p值: %.6f', p_value_welch);
if p_value_welch < 0.001
    fprintf(' ***\n');
elseif p_value_welch < 0.01
    fprintf(' **\n');
elseif p_value_welch < 0.05
    fprintf(' *\n');
else
    fprintf(' ns\n');
end

%% 结果解释
fprintf('\n========== 结果解释 ==========\n');
delta = mean1 - mean4;
pct = delta / mean1 * 100;

if delta < 0
    fprintf('第1组比第4组短 %.2f (%.1f%%)\n', abs(delta), abs(pct));
else
    fprintf('第1组比第4组长 %.2f (%.1f%%)\n', delta, pct);
end

if p_value_welch < 0.05
    fprintf('差异具有统计学显著性 (p<0.05)\n');
else
    fprintf('差异无统计学显著性 (p≥0.05)\n');
end

fprintf('\n说明：\n');
fprintf('  *** p<0.001 (极显著)\n');
fprintf('  **  p<0.01  (很显著)\n');
fprintf('  *   p<0.05  (显著)\n');
fprintf('  ns  p≥0.05  (不显著)\n');

fprintf('\n⚠️ 注意：第4组标准差(%.2f)远大于第1组(%.2f)\n', std4, std1);
fprintf('   说明第4组数据波动很大，可能存在异常值或算法不稳定\n');
fprintf('===================================\n');


