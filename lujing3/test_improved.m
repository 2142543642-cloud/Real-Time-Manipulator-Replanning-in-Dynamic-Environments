%% 测试改进版代码 - 多组参数配置
% 此脚本测试不同参数配置下的成功率

clear; clc; close all;

fprintf('========== 测试 Bi-RRT* 改进版 ==========\n\n');

%% 配置1：标准配置（原始参数）
fprintf('【配置1】标准配置测试\n');
fprintf('----------------------------------------\n');

params1 = struct();
params1.start = [0, 0];
params1.goal = [10, 10];
params1.obstacles = [3, 3, 1.5;
                     7, 5, 1;
                     5, 8, 1.2];
params1.maxIter = 500;
params1.stepSize = 0.8;
params1.goalRadius = 1.0;
params1.searchArea = [0, 12, 0, 12];
params1.splineRes = 0.1;
params1.connectionRadius = 1.5;
params1.rewireRadius = 2.0;
params1.goalBias = 0.1;

testConfiguration(params1, '标准配置');

%% 配置2：保守配置（更容易成功）
fprintf('\n【配置2】保守配置测试（推荐）\n');
fprintf('----------------------------------------\n');

params2 = struct();
params2.start = [0, 0];
params2.goal = [10, 10];
params2.obstacles = [3, 3, 1.5;
                     7, 5, 1;
                     5, 8, 1.2];
params2.maxIter = 800;              % 增加迭代次数
params2.stepSize = 0.6;             % 减小步长
params2.goalRadius = 1.0;
params2.searchArea = [0, 12, 0, 12];
params2.splineRes = 0.1;
params2.connectionRadius = 2.0;     % 增大连接半径
params2.rewireRadius = 2.5;
params2.goalBias = 0.15;            % 增加目标偏置

testConfiguration(params2, '保守配置');

%% 配置3：简单场景（障碍物较少）
fprintf('\n【配置3】简单场景测试\n');
fprintf('----------------------------------------\n');

params3 = struct();
params3.start = [0, 0];
params3.goal = [10, 10];
params3.obstacles = [5, 5, 1.2];    % 只有一个障碍物
params3.maxIter = 500;
params3.stepSize = 0.8;
params3.goalRadius = 1.0;
params3.searchArea = [0, 12, 0, 12];
params3.splineRes = 0.1;
params3.connectionRadius = 1.5;
params3.rewireRadius = 2.0;
params3.goalBias = 0.1;

testConfiguration(params3, '简单场景');

%% 总结建议
fprintf('\n========== 使用建议 ==========\n');
fprintf('如果遇到"未找到路径"错误:\n\n');
fprintf('✓ 方案1：使用保守配置（最推荐）\n');
fprintf('  params.maxIter = 800;\n');
fprintf('  params.stepSize = 0.6;\n');
fprintf('  params.connectionRadius = 2.0;\n\n');

fprintf('✓ 方案2：手动增加迭代次数\n');
fprintf('  params.maxIter = 1000;  %% 或更高\n\n');

fprintf('✓ 方案3：减少障碍物数量或调整位置\n');
fprintf('  检查障碍物是否阻塞了主要路径\n\n');

fprintf('✓ 方案4：多次运行（算法具有随机性）\n');
fprintf('  改进版已内置3次自动重试机制\n\n');

fprintf('===============================\n');

%% 辅助函数

function testConfiguration(params, configName)
    try
        % 验证参数
        validateParams(params);
        
        % 运行单次测试
        tic;
        [~, ~, path, stats] = biRrtStar(params);
        elapsed = toc;
        
        if ~isempty(path)
            fprintf('✓ 成功! 用时: %.3f 秒\n', elapsed);
            fprintf('  路径长度: %.2f\n', computePathLength(path));
            fprintf('  节点数: %d\n', size(path, 1));
            fprintf('  迭代次数: %d\n', stats.iterations);
            fprintf('  配置: %s\n', configName);
        else
            fprintf('✗ 失败（但这是正常的随机现象）\n');
            fprintf('  建议: 再次运行或使用更保守的参数\n');
        end
        
    catch ME
        fprintf('✗ 错误: %s\n', ME.message);
    end
end

function len = computePathLength(path)
    if size(path, 1) < 2
        len = 0;
        return;
    end
    diffs = diff(path, 1, 1);
    len = sum(vecnorm(diffs, 2, 2));
end

