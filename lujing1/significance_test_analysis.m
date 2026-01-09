%% 显著性检验分析 - 对比不同优化方法
% 对比每个算法的：无优化、冗余节点删除、三次样条平滑、融合优化
clc; clear; close all;

%% 说明：需要先运行各个算法文件收集数据
fprintf('========================================\n');
fprintf('显著性检验分析\n');
fprintf('========================================\n');
fprintf('注意：请确保已运行以下文件生成数据：\n');
fprintf('- RRT*系列：untitled7, 8, 9, 11\n');
fprintf('- 双向RRT系列：untitled13, 14, 15\n');
fprintf('- 单向RRT*系列：untitled16, 17, 19, 20\n');
fprintf('========================================\n\n');

%% 1. 定义数据结构 - 手动输入或从workspace读取
% 用户需要运行各个算法后，将数据复制到这里

% ==================== RRT* 系列 ====================
fprintf('\n【RRT* 算法系列】\n');
fprintf('请依次运行以下文件并记录数据：\n');

% 示例数据结构（用户需要替换为实际数据）
RRTstar = struct();

% untitled11 - RRT* 无优化
fprintf('1. 运行 untitled11 (RRT* 无优化)\n');
RRTstar.none.planningTime = [];  % 用户填入30个数据
RRTstar.none.pathLength = [];
RRTstar.none.samplingEff = [];

% untitled8 - RRT* + 贪心剪裁
fprintf('2. 运行 untitled8 (RRT* + 贪心剪裁)\n');
RRTstar.greedy.planningTime = [];
RRTstar.greedy.pathLength = [];  % 剪裁后的路径长度
RRTstar.greedy.samplingEff = [];

% untitled7 - RRT* + 样条平滑
fprintf('3. 运行 untitled7 (RRT* + 样条平滑)\n');
RRTstar.spline.planningTime = [];
RRTstar.spline.pathLength = [];  % 平滑后的路径长度
RRTstar.spline.samplingEff = [];

% untitled9 - RRT* + 贪心 + 样条（融合）
fprintf('4. 运行 untitled9 (RRT* + 贪心 + 样条)\n');
RRTstar.fusion.planningTime = [];
RRTstar.fusion.pathLength = [];  % 融合优化后的路径长度
RRTstar.fusion.samplingEff = [];

%% 2. 自动数据收集模式（推荐）
fprintf('\n========================================\n');
fprintf('自动数据收集模式\n');
fprintf('========================================\n');

% 运行算法并自动收集数据
algorithms = {
    'untitled11', 'RRTstar_none';
    'untitled8',  'RRTstar_greedy';
    'untitled7',  'RRTstar_spline';
    'untitled9',  'RRTstar_fusion';
    'untitled15', 'BiRRT_none';
    'untitled14', 'BiRRT_greedy';
    'untitled13', 'BiRRT_spline';
    'untitled20', 'UniRRTstar_none';
    'untitled17', 'UniRRTstar_greedy';
    'untitled19', 'UniRRTstar_spline';
    'untitled16', 'UniRRTstar_fusion'
};

% 数据存储
allData = struct();

fprintf('是否自动运行所有算法收集数据？(y/n): ');
autoRun = input('', 's');

if strcmpi(autoRun, 'y')
    for i = 1:size(algorithms, 1)
        algFile = algorithms{i, 1};
        algName = algorithms{i, 2};
        
        fprintf('\n运行 %s...\n', algFile);
        try
            % 运行算法
            run(algFile);
            
            % 收集数据（假设变量名是标准的）
            if exist('validPlanningTimes', 'var')
                allData.(algName).planningTime = validPlanningTimes;
                allData.(algName).pathLength = validPathLengths;
                allData.(algName).samplingEff = validSamplingEfficiency;
                
                fprintf('✓ %s 数据收集完成\n', algName);
            else
                fprintf('✗ %s 数据收集失败\n', algName);
            end
            
            % 清理workspace，准备下一个算法
            clearvars -except algorithms allData i algFile algName autoRun
            close all;
            
        catch ME
            fprintf('✗ 运行 %s 时出错: %s\n', algFile, ME.message);
        end
    end
else
    fprintf('\n请手动运行算法并使用手动输入模式。\n');
    return;
end

%% 3. 显著性检验分析
fprintf('\n========================================\n');
fprintf('开始显著性检验分析\n');
fprintf('========================================\n');

% 定义对比组
comparisons = {
    % RRT* 系列
    'RRTstar_none', 'RRTstar_greedy', 'RRT*: 无优化 vs 贪心剪裁';
    'RRTstar_none', 'RRTstar_spline', 'RRT*: 无优化 vs 样条平滑';
    'RRTstar_none', 'RRTstar_fusion', 'RRT*: 无优化 vs 融合优化';
    'RRTstar_greedy', 'RRTstar_fusion', 'RRT*: 贪心剪裁 vs 融合优化';
    'RRTstar_spline', 'RRTstar_fusion', 'RRT*: 样条平滑 vs 融合优化';
    
    % 双向RRT 系列
    'BiRRT_none', 'BiRRT_greedy', '双向RRT: 无优化 vs 贪心剪裁';
    'BiRRT_none', 'BiRRT_spline', '双向RRT: 无优化 vs 样条平滑';
    'BiRRT_greedy', 'BiRRT_spline', '双向RRT: 贪心剪裁 vs 样条平滑';
    
    % 单向RRT* 系列
    'UniRRTstar_none', 'UniRRTstar_greedy', '单向RRT*: 无优化 vs 贪心剪裁';
    'UniRRTstar_none', 'UniRRTstar_spline', '单向RRT*: 无优化 vs 样条平滑';
    'UniRRTstar_none', 'UniRRTstar_fusion', '单向RRT*: 无优化 vs 融合优化';
    'UniRRTstar_greedy', 'UniRRTstar_fusion', '单向RRT*: 贪心剪裁 vs 融合优化';
    'UniRRTstar_spline', 'UniRRTstar_fusion', '单向RRT*: 样条平滑 vs 融合优化'
};

% 存储检验结果
results = struct();
metrics = {'pathLength', 'planningTime', 'samplingEff'};
metricNames = {'路径长度', '规划时间', '采样效率'};

%% 4. 执行配对t检验
fprintf('\n========== 配对t检验结果 ==========\n');

for i = 1:size(comparisons, 1)
    group1 = comparisons{i, 1};
    group2 = comparisons{i, 2};
    compName = comparisons{i, 3};
    
    % 检查数据是否存在
    if ~isfield(allData, group1) || ~isfield(allData, group2)
        fprintf('\n⚠ 跳过 %s (数据不存在)\n', compName);
        continue;
    end
    
    fprintf('\n【%s】\n', compName);
    fprintf('------------------------------------------\n');
    
    for m = 1:length(metrics)
        metric = metrics{m};
        metricName = metricNames{m};
        
        if ~isfield(allData.(group1), metric) || ~isfield(allData.(group2), metric)
            continue;
        end
        
        data1 = allData.(group1).(metric);
        data2 = allData.(group2).(metric);
        
        % 检查数据长度
        if length(data1) ~= length(data2)
            fprintf('  %s: 数据长度不匹配，跳过\n', metricName);
            continue;
        end
        
        % 计算统计量
        mean1 = mean(data1);
        mean2 = mean(data2);
        std1 = std(data1);
        std2 = std(data2);
        
        % 配对t检验
        [h, p, ci, stats] = ttest(data1, data2);
        
        % 计算效应量 (Cohen's d)
        pooledStd = sqrt((std1^2 + std2^2) / 2);
        cohensD = (mean1 - mean2) / pooledStd;
        
        % 存储结果
        resultKey = sprintf('%s_%s_%s', group1, group2, metric);
        results.(resultKey).h = h;
        results.(resultKey).p = p;
        results.(resultKey).tstat = stats.tstat;
        results.(resultKey).df = stats.df;
        results.(resultKey).cohensD = cohensD;
        results.(resultKey).mean1 = mean1;
        results.(resultKey).mean2 = mean2;
        
        % 输出结果
        fprintf('\n  指标: %s\n', metricName);
        fprintf('    组1均值: %.4f ± %.4f\n', mean1, std1);
        fprintf('    组2均值: %.4f ± %.4f\n', mean2, std2);
        fprintf('    t统计量: %.4f (df=%d)\n', stats.tstat, stats.df);
        fprintf('    p值: %.6f', p);
        
        % 显著性标记
        if p < 0.001
            fprintf(' *** (极显著)\n');
        elseif p < 0.01
            fprintf(' ** (非常显著)\n');
        elseif p < 0.05
            fprintf(' * (显著)\n');
        else
            fprintf(' (不显著)\n');
        end
        
        fprintf('    效应量(Cohen''s d): %.4f', cohensD);
        if abs(cohensD) > 0.8
            fprintf(' (大效应)\n');
        elseif abs(cohensD) > 0.5
            fprintf(' (中等效应)\n');
        elseif abs(cohensD) > 0.2
            fprintf(' (小效应)\n');
        else
            fprintf(' (微小效应)\n');
        end
        
        fprintf('    95%%置信区间: [%.4f, %.4f]\n', ci(1), ci(2));
    end
end

%% 5. 方差分析 (ANOVA) - 对比同一算法的所有优化方法
fprintf('\n\n========== 方差分析 (ANOVA) ==========\n');

% RRT* 系列的方差分析
fprintf('\n【RRT* 算法 - 多组对比】\n');
if isfield(allData, 'RRTstar_none')
    groups = {'RRTstar_none', 'RRTstar_greedy', 'RRTstar_spline', 'RRTstar_fusion'};
    groupLabels = {'无优化', '贪心剪裁', '样条平滑', '融合优化'};
    
    performANOVA(allData, groups, groupLabels, 'RRT*');
end

% 双向RRT 系列的方差分析
fprintf('\n【双向RRT 算法 - 多组对比】\n');
if isfield(allData, 'BiRRT_none')
    groups = {'BiRRT_none', 'BiRRT_greedy', 'BiRRT_spline'};
    groupLabels = {'无优化', '贪心剪裁', '样条平滑'};
    
    performANOVA(allData, groups, groupLabels, '双向RRT');
end

% 单向RRT* 系列的方差分析
fprintf('\n【单向RRT* 算法 - 多组对比】\n');
if isfield(allData, 'UniRRTstar_none')
    groups = {'UniRRTstar_none', 'UniRRTstar_greedy', 'UniRRTstar_spline', 'UniRRTstar_fusion'};
    groupLabels = {'无优化', '贪心剪裁', '样条平滑', '融合优化'};
    
    performANOVA(allData, groups, groupLabels, '单向RRT*');
end

%% 6. 可视化对比
fprintf('\n========================================\n');
fprintf('生成可视化图表...\n');
fprintf('========================================\n');

% 为每个算法系列创建箱线图
createComparisonBoxPlots(allData);

fprintf('\n✓ 分析完成！\n');

%% ========== 辅助函数 ==========

%% ANOVA分析函数
function performANOVA(allData, groups, groupLabels, seriesName)
    metrics = {'pathLength', 'planningTime', 'samplingEff'};
    metricNames = {'路径长度', '规划时间 (秒)', '采样效率 (%)'};
    
    for m = 1:length(metrics)
        metric = metrics{m};
        metricName = metricNames{m};
        
        % 收集数据
        dataMatrix = [];
        groupVector = [];
        validGroups = {};
        
        for g = 1:length(groups)
            if isfield(allData, groups{g}) && isfield(allData.(groups{g}), metric)
                data = allData.(groups{g}).(metric);
                dataMatrix = [dataMatrix; data(:)];
                groupVector = [groupVector; repmat({groupLabels{g}}, length(data), 1)];
                validGroups{end+1} = groupLabels{g};
            end
        end
        
        if length(validGroups) < 2
            continue;
        end
        
        % 执行单因素方差分析
        [p, tbl, stats] = anova1(dataMatrix, groupVector, 'off');
        
        fprintf('\n  %s:\n', metricName);
        fprintf('    F统计量: %.4f\n', tbl{2,5});
        fprintf('    p值: %.6f', p);
        
        if p < 0.001
            fprintf(' *** (极显著差异)\n');
        elseif p < 0.01
            fprintf(' ** (非常显著差异)\n');
        elseif p < 0.05
            fprintf(' * (显著差异)\n');
        else
            fprintf(' (无显著差异)\n');
        end
        
        % 事后多重比较 (Tukey HSD)
        if p < 0.05
            fprintf('    执行Tukey HSD事后检验...\n');
            c = multcompare(stats, 'Display', 'off');
            
            for i = 1:size(c, 1)
                g1 = validGroups{c(i,1)};
                g2 = validGroups{c(i,2)};
                pval = c(i,6);
                
                if pval < 0.05
                    fprintf('      %s vs %s: p=%.4f *\n', g1, g2, pval);
                end
            end
        end
    end
end

%% 箱线图可视化函数
function createComparisonBoxPlots(allData)
    % RRT* 系列
    if isfield(allData, 'RRTstar_none')
        figure('Position', [100, 100, 1400, 500]);
        sgtitle('RRT* 算法 - 不同优化方法对比', 'FontSize', 14, 'FontWeight', 'bold');
        
        groups = {'RRTstar_none', 'RRTstar_greedy', 'RRTstar_spline', 'RRTstar_fusion'};
        labels = {'无优化', '贪心剪裁', '样条平滑', '融合优化'};
        
        plotBoxPlots(allData, groups, labels);
    end
    
    % 双向RRT 系列
    if isfield(allData, 'BiRRT_none')
        figure('Position', [100, 100, 1200, 500]);
        sgtitle('双向RRT 算法 - 不同优化方法对比', 'FontSize', 14, 'FontWeight', 'bold');
        
        groups = {'BiRRT_none', 'BiRRT_greedy', 'BiRRT_spline'};
        labels = {'无优化', '贪心剪裁', '样条平滑'};
        
        plotBoxPlots(allData, groups, labels);
    end
    
    % 单向RRT* 系列
    if isfield(allData, 'UniRRTstar_none')
        figure('Position', [100, 100, 1400, 500]);
        sgtitle('单向RRT* 算法 - 不同优化方法对比', 'FontSize', 14, 'FontWeight', 'bold');
        
        groups = {'UniRRTstar_none', 'UniRRTstar_greedy', 'UniRRTstar_spline', 'UniRRTstar_fusion'};
        labels = {'无优化', '贪心剪裁', '样条平滑', '融合优化'};
        
        plotBoxPlots(allData, groups, labels);
    end
end

function plotBoxPlots(allData, groups, labels)
    metrics = {'pathLength', 'planningTime', 'samplingEff'};
    titles = {'路径长度', '规划时间 (秒)', '采样效率 (%)'};
    
    for m = 1:length(metrics)
        subplot(1, 3, m);
        
        dataCell = {};
        validLabels = {};
        
        for g = 1:length(groups)
            if isfield(allData, groups{g}) && isfield(allData.(groups{g}), metrics{m})
                dataCell{end+1} = allData.(groups{g}).(metrics{m});
                validLabels{end+1} = labels{g};
            end
        end
        
        if ~isempty(dataCell)
            boxplot([dataCell{:}], 'Labels', validLabels);
            title(titles{m});
            ylabel(titles{m});
            grid on;
            
            % 旋转x轴标签
            set(gca, 'XTickLabelRotation', 45);
        end
    end
end

