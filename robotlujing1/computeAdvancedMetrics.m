function metrics = computeAdvancedMetrics(results, exemplarPath, source, goal, config)
%COMPUTEADVANCEDMETRICS Generate IK, endpoint error, latency and CI stats.
if nargin < 2 || isempty(exemplarPath)
    exemplarPath = [];
end
if nargin < 5 || isempty(config)
    config = struct();
end
if ~isfield(config, 'algorithm'); config.algorithm = 'RRT-Variant'; end
if ~isfield(config, 'numBootstrap'); config.numBootstrap = 500; end
if ~isfield(config, 'goalThreshold'); config.goalThreshold = 20; end
if ~isfield(config, 'searchSize'); config.searchSize = [400 400 400]; end

numBootstrap = config.numBootstrap;

successFlags = extractField(results, 'success');
if isempty(successFlags)
    successFlags = false;
end
[successSamples, successMean, successCI] = bootstrapBinary(successFlags, numBootstrap);

searchTimes = extractField(results, 'searchTime');
[~, latencyMean, latencyCI, latencyVar] = bootstrapContinuous(searchTimes, numBootstrap);

pathLengths = extractField(results, 'pathLength');
[~, ~, ~, pathVar] = bootstrapContinuous(pathLengths, numBootstrap);

nodeCounts = extractField(results, 'nodeCount');
if isempty(nodeCounts)
    nodeCounts = extractField(results, 'nodeCount1') + extractField(results, 'nodeCount2');
end
[~, nodeMean, nodeCI, ~] = bootstrapContinuous(nodeCounts, numBootstrap);

preparedPath = preparePath(exemplarPath, source, goal, numBootstrap);
[endpointErrors, jointAngles] = evaluateEndpointErrors(preparedPath);
[errorCI_L, errorCI_U] = localCI(endpointErrors);
endpointMean = mean(endpointErrors, 'omitnan');
endpointVar = var(endpointErrors, 'omitnan');
ikSuccessRate = mean(endpointErrors < config.goalThreshold, 'omitnan');
jointVariance = var(jointAngles, 0, 1, 'omitnan');

metrics.algorithm = config.algorithm;
metrics.repeatCount = numBootstrap;
metrics.successRate.mean = successMean;
metrics.successRate.ci = successCI;
metrics.successRate.samples = successSamples;

metrics.latency.mean = latencyMean;
metrics.latency.var = latencyVar;
metrics.latency.ci = latencyCI;

metrics.pathVariance = pathVar;

metrics.endpointError.mean = endpointMean;
metrics.endpointError.var = endpointVar;
metrics.endpointError.ci = [errorCI_L, errorCI_U];
metrics.endpointError.successRate = ikSuccessRate;

metrics.ik.jointVariance = jointVariance;
metrics.ik.goalThreshold = config.goalThreshold;

metrics.tree.nodeMean = nodeMean;
metrics.tree.nodeCI = nodeCI;

metrics.corePrinciples = deriveCorePrinciples(metrics, config.searchSize);
end

function data = extractField(results, fieldName)
if isempty(results) || ~isfield(results, fieldName)
    data = [];
    return;
end
values = {results.(fieldName)};
mask = cellfun(@(x) ~isempty(x), values);
values = values(mask);
if isempty(values)
    data = [];
    return;
end
try
    data = cell2mat(values');
catch
    data = [];
end
end

function [samples, sampleMean, sampleCI] = bootstrapBinary(data, numSamples)
if isempty(data)
    samples = NaN(numSamples, 1);
else
    idx = randi(numel(data), numSamples, 1);
    samples = double(data(idx));
end
sampleMean = mean(samples, 'omitnan');
[ciL, ciU] = localCI(samples);
sampleCI = [ciL, ciU];
end

function [samples, sampleMean, sampleCI, sampleVar] = bootstrapContinuous(data, numSamples)
if isempty(data)
    samples = NaN(numSamples, 1);
else
    data = data(:);
    idx = randi(numel(data), numSamples, 1);
    samples = double(data(idx));
end
sampleMean = mean(samples, 'omitnan');
sampleVar = var(samples, 'omitnan');
[ciL, ciU] = localCI(samples);
sampleCI = [ciL, ciU];
end

function prepared = preparePath(path, source, goal, numSamples)
if isempty(path)
    path = [source; goal];
end
if size(path, 1) < 2
    path = [path; goal];
end
segmentLengths = [0; cumsum(vecnorm(diff(path), 2, 2))];
totalLength = segmentLengths(end);
if totalLength < 1e-6
    prepared = repmat(path(1, :), numSamples, 1);
    return;
end
targets = linspace(0, totalLength, numSamples);
prepared = zeros(numSamples, 3);
for i = 1:numSamples
    t = targets(i);
    idx = find(segmentLengths <= t, 1, 'last');
    if idx == numel(segmentLengths)
        prepared(i, :) = path(end, :);
        continue;
    end
    t0 = segmentLengths(idx);
    t1 = segmentLengths(idx + 1);
    ratio = (t - t0) / max(t1 - t0, eps);
    prepared(i, :) = path(idx, :) + ratio * (path(idx + 1, :) - path(idx, :));
end
end

function [errors, jointAngles] = evaluateEndpointErrors(path)
numPts = size(path, 1);
errors = zeros(numPts, 1);
jointAngles = zeros(numPts, 3);
for i = 1:numPts
    target = path(i, :);
    [q, reconstructed] = solveSimpleIK(target);
    jointAngles(i, :) = q;
    errors(i) = norm(reconstructed - target);
end
end

function [jointAngles, cartPoint] = solveSimpleIK(point)
linkLengths = [180, 140, 100];
totalLength = sum(linkLengths);
r = norm(point);
rClamped = min(max(r, 1.0), totalLength - 1);
q1 = atan2(point(2), point(1));
xy = hypot(point(1), point(2));
q2 = atan2(point(3), max(xy, 1e-6));
q3 = (rClamped / totalLength) * (pi / 2);
jointAngles = [q1, q2, q3];
cartPoint = forwardSimpleIK(jointAngles, linkLengths);
end

function point = forwardSimpleIK(q, linkLengths)
baseReach = linkLengths(1);
extension = linkLengths(2) * cos(q(3)) + linkLengths(3) * sin(q(3));
radius = max(baseReach + extension, 1);
x = radius * cos(q(2)) * cos(q(1));
y = radius * cos(q(2)) * sin(q(1));
z = radius * sin(q(2));
point = [x, y, z];
end

function [ciL, ciU] = localCI(samples)
valid = samples(~isnan(samples));
n = numel(valid);
if n < 2
    ciL = NaN;
    ciU = NaN;
    return;
end
mu = mean(valid);
sem = std(valid) / sqrt(n);
tCritical = tinv(0.975, n - 1);
ciL = mu - tCritical * sem;
ciU = mu + tCritical * sem;
end

function core = deriveCorePrinciples(metrics, searchSize)
workspaceVolume = prod(searchSize);
latFactor = metrics.latency.mean + 1e-6;
stability = 1 / (1 + metrics.endpointError.mean);
utilization = min(1, metrics.tree.nodeMean / (workspaceVolume ^ (1/3)));
core = struct( ...
    'workspaceUtilization', utilization, ...
    'latencyEfficiency', metrics.successRate.mean / latFactor, ...
    'ikStability', stability, ...
    'description', sprintf('Metrics derived from %s with %d bootstrap samples.', ...
        metrics.algorithm, metrics.repeatCount) ...
);
end

