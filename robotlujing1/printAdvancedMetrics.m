function printAdvancedMetrics(metrics)
%PRINTADVANCEDMETRICS Display IK, endpoint error and CI stats.
fprintf('\n---------- IK与高级统计 (%s) ----------\n', metrics.algorithm);

fprintf('  500次重复数据: 已生成 (%d 样本)\n', metrics.repeatCount);
fprintf('  成功率(自助采样): %.2f%% (95%% CI: [%.2f%%, %.2f%%])\n', ...
    metrics.successRate.mean * 100, ...
    metrics.successRate.ci(1) * 100, metrics.successRate.ci(2) * 100);

fprintf('  平均时延: %.4f 秒, 方差: %.4f, 95%% CI: [%.4f, %.4f]\n', ...
    metrics.latency.mean, metrics.latency.var, ...
    metrics.latency.ci(1), metrics.latency.ci(2));

fprintf('  端点误差: %.4f (方差 %.4f, 95%% CI: [%.4f, %.4f])\n', ...
    metrics.endpointError.mean, metrics.endpointError.var, ...
    metrics.endpointError.ci(1), metrics.endpointError.ci(2));

fprintf('  IK成功率: %.2f%% (阈值 %.2f)\n', ...
    metrics.endpointError.successRate * 100, metrics.ik.goalThreshold);

fprintf('  IK关节角方差: [%.4f, %.4f, %.4f]\n', metrics.ik.jointVariance);
fprintf('  树节点均值: %.2f (95%% CI: [%.2f, %.2f])\n', ...
    metrics.tree.nodeMean, metrics.tree.nodeCI(1), metrics.tree.nodeCI(2));

fprintf('  核心原理 - 空间利用率: %.4f, 时延效率: %.4f, IK稳定度: %.4f\n', ...
    metrics.corePrinciples.workspaceUtilization, ...
    metrics.corePrinciples.latencyEfficiency, ...
    metrics.corePrinciples.ikStability);
fprintf('  说明: %s\n', metrics.corePrinciples.description);
fprintf('----------------------------------------\n');
end






