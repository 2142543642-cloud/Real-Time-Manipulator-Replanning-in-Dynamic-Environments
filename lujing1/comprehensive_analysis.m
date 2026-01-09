%% 路径规划算法综合显著性检验分析
% 自动加载已保存的.mat文件，进行统计分析和可视化
% 作者：AI Assistant
% 日期：2025-10-25

clc; clear; close all;

fprintf('╔════════════════════════════════════════════════════════════╗\n');
fprintf('║     路径规划算法综合显著性检验分析系统                    ║\n');
fprintf('╚════════════════════════════════════════════════════════════╝\n\n');

%% 1. 自动加载数据
fprintf('【步骤1】加载数据文件...\n');

% 定义数据文件映射
dataFiles = {
    'results_rrtstar_noopt.mat',    'RRTstar',   '无优化',     'validPathLengths';
    'results_rrtstar_greedy.mat',   'RRTstar',   '贪心剪裁',   'validClippedPathLengths';
    'results_rrtstar_spline.mat',   'RRTstar',   '样条平滑',   'validSplinePathLengths';
    'results_rrtstar_fusion.mat',   'RRTstar',   '贪心+样条',  'validSplinePathLengths';
    'results_birrt_noopt.mat',      'BiRRT',     '无优化',     'validPathLengths';
    'results_birrt_greedy.mat',     'BiRRT',     '贪心剪裁',   'validClippedPathLengths';
    'results_birrt_spline.mat',     'BiRRT',     '样条平滑',   'validSplinePathLengths';
    'results_unirrt_noopt.mat',     'UniRRTstar','无优化',     'validPathLengths';
    'results_unirrt_greedy.mat',    'UniRRTstar','贪心剪裁',   'validClippedPathLengths';
    'results_unirrt_spline.mat',    'UniRRTstar','改进样条',   'validSplinePathLengths';
    'results_unirrt_fusion.mat',    'UniRRTstar','贪心+样条',  'validSplinePathLengths';
};

% 加载数据
allData = struct();
loadedCount = 0;

for i = 1:size(dataFiles, 1)
    fileName = dataFiles{i, 1};
    series = dataFiles{i, 2};
    method = dataFiles{i, 3};
    pathVar = dataFiles{i, 4};
    
    if exist(fileName, 'file')
        data = load(fileName);
        
        % 创建数据结构
        if ~isfield(allData, series)
            allData.(series) = struct();
        end
        
        % 存储数据（使用安全的字段名）
        safeMethod = strrep(strrep(method, '+', '_'), ' ', '');
        allData.(series).(safeMethod).time = data.validPlanningTimes;
        allData.(series).(safeMethod).path = data.(pathVar);
        allData.(series).(safeMethod).eff = data.validSamplingEfficiency;
        allData.(series).(safeMethod).name = method;
        
        fprintf('  ✓ %s - %s\n', series, method);
        loadedCount = loadedCount + 1;
    else
        fprintf('  ✗ 未找到: %s\n', fileName);
    end
end

fprintf('\n成功加载 %d/%d 个数据文件\n\n', loadedCount, size(dataFiles, 1));

if loadedCount == 0
    error('没有找到任何数据文件！请先运行算法生成数据。');
end

%% 2. 生成汇总统计表
fprintf('【步骤2】生成汇总统计表...\n\n');

% 创建表格
seriesList = fieldnames(allData);
summaryTable = {};
rowIdx = 1;

for s = 1:length(seriesList)
    seriesName = seriesList{s};
    methods = fieldnames(allData.(seriesName));
    
    % 中文系列名
    switch seriesName
        case 'RRTstar', cnName = 'RRT*系列';
        case 'BiRRT', cnName = '双向RRT系列';
        case 'UniRRTstar', cnName = '单向RRT*系列';
        otherwise, cnName = seriesName;
    end
    
    for m = 1:length(methods)
        methodName = methods{m};
        data = allData.(seriesName).(methodName);
        
        % 计算统计量
        meanTime = mean(data.time);
        stdTime = std(data.time);
        meanPath = mean(data.path);
        stdPath = std(data.path);
        meanEff = mean(data.eff);
        stdEff = std(data.eff);
        
        % 添加到表格
        summaryTable{rowIdx, 1} = cnName;
        summaryTable{rowIdx, 2} = data.name;
        summaryTable{rowIdx, 3} = sprintf('%.4f±%.4f', meanTime, stdTime);
        summaryTable{rowIdx, 4} = sprintf('%.2f±%.2f', meanPath, stdPath);
        summaryTable{rowIdx, 5} = sprintf('%.2f±%.2f', meanEff, stdEff);
        summaryTable{rowIdx, 6} = length(data.path);
        rowIdx = rowIdx + 1;
    end
end

% 打印表格
fprintf('╔════════════════════════════════════════════════════════════════════════════════╗\n');
fprintf('║                              算法性能汇总表                                     ║\n');
fprintf('╠═══════════════╦═══════════╦═════════════════╦═════════════════╦═══════════════╣\n');
fprintf('║  系列         ║  方法     ║  规划时间(秒)   ║  路径长度       ║  采样效率(%%) ║\n');
fprintf('╠═══════════════╬═══════════╬═════════════════╬═════════════════╬═══════════════╣\n');

for i = 1:size(summaryTable, 1)
    fprintf('║ %-13s ║ %-9s ║ %-15s ║ %-15s ║ %-13s ║\n', ...
        summaryTable{i,1}, summaryTable{i,2}, summaryTable{i,3}, ...
        summaryTable{i,4}, summaryTable{i,5});
end

fprintf('╚═══════════════╩═══════════╩═════════════════╩═════════════════╩═══════════════╝\n\n');

%% 3. 系列内对比分析
fprintf('【步骤3】系列内显著性检验...\n\n');

comparisonResults = {};
resultIdx = 1;

for s = 1:length(seriesList)
    seriesName = seriesList{s};
    methods = fieldnames(allData.(seriesName));
    
    % 中文系列名
    switch seriesName
        case 'RRTstar', cnName = 'RRT*系列';
        case 'BiRRT', cnName = '双向RRT系列';
        case 'UniRRTstar', cnName = '单向RRT*系列';
        otherwise, cnName = seriesName;
    end
    
    fprintf('─────【%s】─────\n', cnName);
    
    % 对比每个方法与其他方法
    for i = 1:length(methods)
        for j = i+1:length(methods)
            method1 = methods{i};
            method2 = methods{j};
            
            data1 = allData.(seriesName).(method1);
            data2 = allData.(seriesName).(method2);
            
            % 配对t检验（路径长度）
            [~, p_path, ~, stats_path] = ttest(data1.path, data2.path);
            
            % Cohen's d（效应量）
            pooled_std = sqrt((std(data1.path)^2 + std(data2.path)^2) / 2);
            cohens_d = (mean(data1.path) - mean(data2.path)) / pooled_std;
            
            % 显著性标记
            if p_path < 0.001
                sig = '***';
            elseif p_path < 0.01
                sig = '**';
            elseif p_path < 0.05
                sig = '*';
            else
                sig = 'ns';
            end
            
            % 打印结果
            fprintf('  %s vs %s:\n', data1.name, data2.name);
            fprintf('    路径长度: %.2f vs %.2f, t=%.3f, p=%.4f %s, d=%.3f\n', ...
                mean(data1.path), mean(data2.path), stats_path.tstat, p_path, sig, cohens_d);
            
            % 保存结果
            comparisonResults{resultIdx, 1} = cnName;
            comparisonResults{resultIdx, 2} = data1.name;
            comparisonResults{resultIdx, 3} = data2.name;
            comparisonResults{resultIdx, 4} = mean(data1.path);
            comparisonResults{resultIdx, 5} = mean(data2.path);
            comparisonResults{resultIdx, 6} = p_path;
            comparisonResults{resultIdx, 7} = sig;
            comparisonResults{resultIdx, 8} = cohens_d;
            resultIdx = resultIdx + 1;
        end
    end
    fprintf('\n');
end

%% 4. 跨系列对比（相同优化方法）
fprintf('【步骤4】跨系列对比（相同优化方法）...\n\n');

% 对比三个系列的无优化版本
if isfield(allData, 'RRTstar') && isfield(allData.RRTstar, '无优化') && ...
   isfield(allData, 'BiRRT') && isfield(allData.BiRRT, '无优化') && ...
   isfield(allData, 'UniRRTstar') && isfield(allData.UniRRTstar, '无优化')
    
    fprintf('─────【无优化方法跨系列对比】─────\n');
    
    rrt_noopt = allData.RRTstar.无优化;
    birrt_noopt = allData.BiRRT.无优化;
    uni_noopt = allData.UniRRTstar.无优化;
    
    % RRT* vs 双向RRT
    [~, p] = ttest2(rrt_noopt.path, birrt_noopt.path);
    fprintf('  RRT* vs 双向RRT: %.2f vs %.2f, p=%.4f %s\n', ...
        mean(rrt_noopt.path), mean(birrt_noopt.path), p, getSignificanceLabel(p));
    
    % RRT* vs 单向RRT*
    [~, p] = ttest2(rrt_noopt.path, uni_noopt.path);
    fprintf('  RRT* vs 单向RRT*: %.2f vs %.2f, p=%.4f %s\n', ...
        mean(rrt_noopt.path), mean(uni_noopt.path), p, getSignificanceLabel(p));
    
    % 双向RRT vs 单向RRT*
    [~, p] = ttest2(birrt_noopt.path, uni_noopt.path);
    fprintf('  双向RRT vs 单向RRT*: %.2f vs %.2f, p=%.4f %s\n\n', ...
        mean(birrt_noopt.path), mean(uni_noopt.path), p, getSignificanceLabel(p));
end

%% 5. 生成可视化图表
fprintf('【步骤5】生成可视化图表...\n\n');

% 图1：路径长度对比箱线图
figure('Position', [100, 100, 1400, 800]);
sgtitle('路径规划算法性能对比分析', 'FontSize', 16, 'FontWeight', 'bold');

subplot(2, 2, 1);
hold on;
plotData = [];
plotLabels = {};
colorMap = [0.2 0.6 0.8; 0.8 0.4 0.2; 0.6 0.4 0.8; 0.4 0.8 0.4];
colorIdx = 1;

for s = 1:length(seriesList)
    seriesName = seriesList{s};
    methods = fieldnames(allData.(seriesName));
    
    for m = 1:length(methods)
        methodName = methods{m};
        data = allData.(seriesName).(methodName);
        
        switch seriesName
            case 'RRTstar', prefix = 'R*';
            case 'BiRRT', prefix = 'Bi';
            case 'UniRRTstar', prefix = 'U*';
            otherwise, prefix = '';
        end
        
        plotData = [plotData; data.path];
        plotLabels{end+1} = sprintf('%s-%s', prefix, data.name);
        
        % 绘制箱线图
        boxplot(data.path, 'positions', length(plotLabels), 'Colors', colorMap(mod(colorIdx-1,4)+1,:), 'Width', 0.5);
        colorIdx = colorIdx + 1;
    end
end

set(gca, 'XTick', 1:length(plotLabels), 'XTickLabel', plotLabels, 'XTickLabelRotation', 45);
ylabel('路径长度');
title('路径长度对比');
grid on;

% 图2：规划时间对比
subplot(2, 2, 2);
hold on;
xPos = 1;

for s = 1:length(seriesList)
    seriesName = seriesList{s};
    methods = fieldnames(allData.(seriesName));
    
    for m = 1:length(methods)
        methodName = methods{m};
        data = allData.(seriesName).(methodName);
        
        bar(xPos, mean(data.time), 'FaceColor', colorMap(mod(xPos-1,4)+1,:));
        errorbar(xPos, mean(data.time), std(data.time), 'k', 'LineWidth', 1.5);
        xPos = xPos + 1;
    end
end

set(gca, 'XTick', 1:length(plotLabels), 'XTickLabel', plotLabels, 'XTickLabelRotation', 45);
ylabel('规划时间 (秒)');
title('规划时间对比');
grid on;

% 图3：采样效率对比
subplot(2, 2, 3);
hold on;
xPos = 1;

for s = 1:length(seriesList)
    seriesName = seriesList{s};
    methods = fieldnames(allData.(seriesName));
    
    for m = 1:length(methods)
        methodName = methods{m};
        data = allData.(seriesName).(methodName);
        
        bar(xPos, mean(data.eff), 'FaceColor', colorMap(mod(xPos-1,4)+1,:));
        errorbar(xPos, mean(data.eff), std(data.eff), 'k', 'LineWidth', 1.5);
        xPos = xPos + 1;
    end
end

set(gca, 'XTick', 1:length(plotLabels), 'XTickLabel', plotLabels, 'XTickLabelRotation', 45);
ylabel('采样效率 (%)');
title('采样效率对比');
grid on;

% 图4：效应量热图
subplot(2, 2, 4);
if ~isempty(comparisonResults)
    % 提取p值矩阵用于可视化
    numComparisons = size(comparisonResults, 1);
    pValues = cell2mat(comparisonResults(:, 6));
    
    bar(1:numComparisons, -log10(pValues));
    hold on;
    yline(-log10(0.05), 'r--', 'LineWidth', 2, 'DisplayName', 'p=0.05');
    yline(-log10(0.01), 'g--', 'LineWidth', 2, 'DisplayName', 'p=0.01');
    yline(-log10(0.001), 'b--', 'LineWidth', 2, 'DisplayName', 'p=0.001');
    
    xlabel('对比序号');
    ylabel('-log10(p值)');
    title('显著性水平可视化');
    legend('Location', 'best');
    grid on;
end

fprintf('✓ 图表已生成\n\n');

%% 6. 导出结果报告
fprintf('【步骤6】保存分析结果...\n');

% 保存汇总数据
save('comprehensive_analysis_results.mat', 'allData', 'summaryTable', 'comparisonResults');
fprintf('  ✓ 数据已保存到: comprehensive_analysis_results.mat\n');

% 导出到CSV
try
    % 汇总表
    T1 = cell2table(summaryTable, 'VariableNames', ...
        {'系列', '方法', '规划时间', '路径长度', '采样效率', '样本数'});
    writetable(T1, 'summary_statistics.csv', 'Encoding', 'UTF-8');
    fprintf('  ✓ 汇总统计已导出: summary_statistics.csv\n');
    
    % 对比结果
    if ~isempty(comparisonResults)
        T2 = cell2table(comparisonResults, 'VariableNames', ...
            {'系列', '方法1', '方法2', '均值1', '均值2', 'p值', '显著性', 'Cohens_d'});
        writetable(T2, 'comparison_results.csv', 'Encoding', 'UTF-8');
        fprintf('  ✓ 对比结果已导出: comparison_results.csv\n');
    end
catch
    fprintf('  ! CSV导出失败（可能不支持中文）\n');
end

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════════╗\n');
fprintf('║                   分析完成！                                ║\n');
fprintf('║                                                            ║\n');
fprintf('║  生成文件：                                                 ║\n');
fprintf('║  1. comprehensive_analysis_results.mat (完整数据)           ║\n');
fprintf('║  2. summary_statistics.csv (汇总统计表)                     ║\n');
fprintf('║  3. comparison_results.csv (对比结果)                       ║\n');
fprintf('║  4. Figure 1 (可视化图表)                                   ║\n');
fprintf('╚════════════════════════════════════════════════════════════╝\n');

%% 辅助函数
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


