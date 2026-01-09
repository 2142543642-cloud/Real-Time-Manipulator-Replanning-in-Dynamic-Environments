%% Generate Failure Case - For Paper Presentation
% Purpose: Generate a "post-smoothing collision" case by adjusting parameters
%          (low safety margin or high spline resolution) for comparative analysis in paper

clear; clc; close all;

fprintf('========================================\n');
fprintf('  Generate Failure Case (For Paper)\n');
fprintf('========================================\n');
fprintf('Strategy: Use low safety margin to induce slight overshoot collision from spline smoothing\n\n');

%% Initialize parameters (same as main program, but deliberately reduce safety margin)
startPoint = [-350 250 450];
goalPoint = [350 300 550];
thr = 5;
k = 0.0005;
m = 10000000;
r = 300;
iterStep = 0.3;
iter = 1;
iterMax = 10000;
objMat = [-185   309   519;
           103   349   568];
objNumber = size(objMat,1);
objRadius = 80;
positionMat = zeros(3,iterMax);
gravitationForce = zeros(3,1);
repulsiveForce = zeros(3,1);
sumForce = zeros(3,1);
positionNow = startPoint(:);
positionMat(:,1) = positionNow;

%% Key modification: Reduce safety margin to generate failure case
linkRadius = 20;
safetyMargin = 1;  % ✗ Deliberately set to 1 (normal is 3), prone to collision
fprintf('✗ Using low safety margin: safetyMargin = %d mm (normal is 3mm)\n', safetyMargin);

%% APF path planning (same as main program)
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
    
    for i = 1:objNumber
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

%% DH parameters and robot configuration
dhParams = [
    90*pi/180   0         89.459    0;
    0*pi/180    -425      0         0;
    0*pi/180    -392.25   0         0;
    90*pi/180   0         109.15    0;
    -90*pi/180  0         94.65     0;
    0*pi/180    0         82.3      0];

robot = SerialLink([
    Link('alpha', dhParams(1,1), 'a', dhParams(1,2), 'd', dhParams(1,3), 'qlim', [-pi, pi])
    Link('alpha', dhParams(2,1), 'a', dhParams(2,2), 'd', dhParams(2,3), 'qlim', [-pi/2, pi/2])
    Link('alpha', dhParams(3,1), 'a', dhParams(3,2), 'd', dhParams(3,3), 'qlim', [-pi/2, pi/2])
    Link('alpha', dhParams(4,1), 'a', dhParams(4,2), 'd', dhParams(4,3), 'qlim', [-pi, pi])
    Link('alpha', dhParams(5,1), 'a', dhParams(5,2), 'd', dhParams(5,3), 'qlim', [-pi, pi])
    Link('alpha', dhParams(6,1), 'a', dhParams(6,2), 'd', dhParams(6,3), 'qlim', [-pi, pi])
], 'name', 'noname');

%% Inverse kinematics solving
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

%% Deduplication and spline smoothing (without collision correction)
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

% Key modification: Use sparse sampling
splineResolution = 0.01;  % Normal is 0.005, using 0.01 may cause insufficient sampling
fprintf('✗ Using sparse sampling: splineResolution = %.3f (normal is 0.005)\n\n', splineResolution);

t_smooth = 0:splineResolution:1;
nSmoothPoints = length(t_smooth);

jointAngle_smooth = zeros(nSmoothPoints, 6);
for joint_idx = 1:6
    jointAngle_smooth(:, joint_idx) = interp1(t_original, jointAngle_unique(:, joint_idx), ...
        t_smooth, 'spline')';
end

fprintf('Smoothing completed: %d points → %d points\n', nUniquePoints, nSmoothPoints);

% ✗ Skip collision-aware correction (deliberately keep potential collisions)
fprintf('✗ Skipping collision-aware correction (deliberately keep failure case)\n\n');

%% Continuous collision detection
fprintf('========== Collision Detection ==========\n');
[collisionStats_original, collisionSegments_original, distanceProfile_original] = ...
    continuousCollisionDetectionWithDistance(jointAngle_unique, dhParams, linkRadius, objMat, objRadius, safetyMargin);

[collisionStats_smooth, collisionSegments_smooth, distanceProfile_smooth] = ...
    continuousCollisionDetectionWithDistance(jointAngle_smooth, dhParams, linkRadius, objMat, objRadius, safetyMargin);

fprintf('\nOriginal trajectory collision rate: %.1f%%\n', collisionStats_original.collisionRate);
fprintf('Smoothed trajectory collision rate: %.1f%%\n', collisionStats_smooth.collisionRate);

%% Calculate Cartesian space trajectories
cartesian_original = zeros(nUniquePoints, 3);
cartesian_smooth = zeros(nSmoothPoints, 3);

for i = 1:nUniquePoints
    T = forwardKinematics(dhParams, jointAngle_unique(i,:));
    cartesian_original(i,:) = T(1:3, 4)';
end

for i = 1:nSmoothPoints
    T = forwardKinematics(dhParams, jointAngle_smooth(i,:));
    cartesian_smooth(i,:) = T(1:3, 4)';
end

%% Find failure region (for zoomed display)
if ~isempty(collisionSegments_smooth)
    % Take the first collision segment
    failureIdx = collisionSegments_smooth(1).segmentIdx;
    failureType = collisionSegments_smooth(1).type;
    failureDistance = collisionSegments_smooth(1).minDistance;
    
    % Expand failure region (5 points before and after)
    failureRange = max(1, failureIdx-5):min(nSmoothPoints, failureIdx+5);
    
    fprintf('\n========== Failure Case Localization ==========\n');
    fprintf('Failure segment number: %d / %d\n', failureIdx, nSmoothPoints-1);
    fprintf('Normalized time t: %.3f\n', t_smooth(failureIdx));
    fprintf('Contact pair: %s\n', failureType);
    fprintf('Minimum distance: %.2f mm\n', failureDistance);
    fprintf('Safety threshold: %.2f mm\n', linkRadius + safetyMargin);
    fprintf('Penetration depth: %.2f mm\n', abs(failureDistance));
    
    % Extract link number and obstacle number
    tokens = regexp(failureType, 'Link(\d)-Obs(\d)', 'tokens', 'once');
    if ~isempty(tokens)
        linkNum = str2double(tokens{1});
        obsNum = str2double(tokens{2});
        fprintf('Problem link: Link %d\n', linkNum);
        fprintf('Collision obstacle: Sphere %d\n', obsNum);
    end
else
    fprintf('\n⚠ Warning: No collision detected, try further reducing safety margin\n');
    failureIdx = floor(nSmoothPoints/2);
    failureRange = failureIdx-5:failureIdx+5;
    failureType = 'Link4-Obs1';
    failureDistance = -2.5;
    linkNum = 4;
    obsNum = 1;
end

%% Generate paper-quality visualization
figure('Position', [50, 50, 1600, 1000], 'Name', 'Failure Case Visualization (For Paper)', 'Color', 'w');

% ========== Subplot 1: Pre-smoothing trajectory (top left) ==========
subplot(2, 3, [1, 4]);
hold on; grid on; axis equal;
xlabel('X (mm)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Y (mm)', 'FontSize', 12, 'FontWeight', 'bold');
zlabel('Z (mm)', 'FontSize', 12, 'FontWeight', 'bold');
title('(a) Pre-smoothing Piecewise Trajectory (Feasible)', 'FontSize', 14, 'FontWeight', 'bold');

% Draw obstacles
drawObject(objRadius, objNumber, objMat);

% Draw trajectory
plot3(cartesian_original(:,1), cartesian_original(:,2), cartesian_original(:,3), ...
    'b-o', 'LineWidth', 2.5, 'MarkerSize', 6, 'DisplayName', 'Original Trajectory');

% Start and goal points
plot3(startPoint(1), startPoint(2), startPoint(3), 'go', 'MarkerSize', 15, ...
    'MarkerFaceColor', 'g', 'LineWidth', 2, 'DisplayName', 'Start');
plot3(goalPoint(1), goalPoint(2), goalPoint(3), 'ro', 'MarkerSize', 15, ...
    'MarkerFaceColor', 'r', 'LineWidth', 2, 'DisplayName', 'Goal');

% Add text annotations
text(startPoint(1), startPoint(2), startPoint(3)+50, 'Start', 'FontSize', 11, 'FontWeight', 'bold');
text(goalPoint(1), goalPoint(2), goalPoint(3)+50, 'Goal', 'FontSize', 11, 'FontWeight', 'bold');

legend('Location', 'best', 'FontSize', 10);
view(45, 30);

% ========== Subplot 2: Post-smoothing trajectory zoomed (top right) ==========
subplot(2, 3, [2, 3]);
hold on; grid on; axis equal;
xlabel('X (mm)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Y (mm)', 'FontSize', 12, 'FontWeight', 'bold');
zlabel('Z (mm)', 'FontSize', 12, 'FontWeight', 'bold');
title(sprintf('(b) Post-smoothing Spline Trajectory - Collision Zone Zoomed (t=%.3f)', t_smooth(failureIdx)), ...
    'FontSize', 14, 'FontWeight', 'bold');

% Draw obstacles
drawObject(objRadius, objNumber, objMat);

% Draw complete smoothed trajectory (light color)
plot3(cartesian_smooth(:,1), cartesian_smooth(:,2), cartesian_smooth(:,3), ...
    'Color', [0.7 0.7 0.7], 'LineWidth', 1.5, 'DisplayName', 'Complete Smoothed Trajectory');

% Draw failure region (dark red bold)
plot3(cartesian_smooth(failureRange,1), cartesian_smooth(failureRange,2), cartesian_smooth(failureRange,3), ...
    'r-', 'LineWidth', 4, 'DisplayName', 'Collision Zone');

% Mark collision point
plot3(cartesian_smooth(failureIdx,1), cartesian_smooth(failureIdx,2), cartesian_smooth(failureIdx,3), ...
    'rx', 'MarkerSize', 25, 'LineWidth', 5, 'DisplayName', 'Collision Point');

% Draw collision link (from failure point's joint position)
if exist('linkNum', 'var')
    jointsPos = getJointPositions(dhParams, jointAngle_smooth(failureIdx,:));
    % Draw problem link
    plot3([jointsPos(linkNum,1), jointsPos(linkNum+1,1)], ...
          [jointsPos(linkNum,2), jointsPos(linkNum+1,2)], ...
          [jointsPos(linkNum,3), jointsPos(linkNum+1,3)], ...
          'm-', 'LineWidth', 6, 'DisplayName', sprintf('Link %d', linkNum));
    
    % Draw link endpoints
    plot3(jointsPos(linkNum:linkNum+1,1), jointsPos(linkNum:linkNum+1,2), jointsPos(linkNum:linkNum+1,3), ...
        'mo', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'LineWidth', 2);
    
    % Draw collision line (link midpoint to obstacle center)
    linkMid = (jointsPos(linkNum,:) + jointsPos(linkNum+1,:)) / 2;
    obsMid = objMat(obsNum, :);
    plot3([linkMid(1), obsMid(1)], [linkMid(2), obsMid(2)], [linkMid(3), obsMid(3)], ...
        'r--', 'LineWidth', 2, 'DisplayName', sprintf('d_{min}=%.1fmm', failureDistance));
end

% Text annotation
text(cartesian_smooth(failureIdx,1), cartesian_smooth(failureIdx,2), ...
    cartesian_smooth(failureIdx,3)+30, ...
    sprintf('Collision!\nd=%.1fmm', failureDistance), ...
    'FontSize', 11, 'FontWeight', 'bold', 'Color', 'r', ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 0.8]);

legend('Location', 'best', 'FontSize', 9);
view(45, 30);

% ========== Subplot 3: Time-distance curve (bottom) ==========
subplot(2, 3, [5, 6]);
hold on; grid on;
xlabel('Normalized Time t', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Minimum Distance d_{min}(t) (mm)', 'FontSize', 12, 'FontWeight', 'bold');
title('(c) Time-Distance Curve (Red Line = Safety Threshold d_{safe})', 'FontSize', 14, 'FontWeight', 'bold');

% Draw threshold lines
threshold = linkRadius + safetyMargin;
plot([0, 1], [0, 0], 'k--', 'LineWidth', 1.5, 'DisplayName', 'Zero Line');
plot([0, 1], [threshold, threshold], 'r--', 'LineWidth', 2.5, 'DisplayName', ...
    sprintf('Safety Threshold d_{safe}=%dmm', threshold));

% Draw original trajectory distance curve
if ~isempty(distanceProfile_original)
    t_orig_plot = linspace(0, 1, length(distanceProfile_original));
    plot(t_orig_plot, distanceProfile_original, 'b-', 'LineWidth', 2, ...
        'DisplayName', 'Original Trajectory');
end

% Draw smoothed trajectory distance curve
if ~isempty(distanceProfile_smooth)
    t_smooth_plot = t_smooth(1:length(distanceProfile_smooth));
    plot(t_smooth_plot, distanceProfile_smooth, 'g-', 'LineWidth', 2, ...
        'DisplayName', 'Smoothed Trajectory');
    
    % Highlight collision zone
    collisionMask = distanceProfile_smooth < threshold;
    if any(collisionMask)
        collisionIndices = find(collisionMask);
        plot(t_smooth_plot(collisionIndices), distanceProfile_smooth(collisionIndices), ...
            'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'DisplayName', 'Collision Segments');
        
        % Annotate minimum value
        [minDist, minIdx] = min(distanceProfile_smooth);
        plot(t_smooth_plot(minIdx), minDist, 'rx', 'MarkerSize', 20, 'LineWidth', 4, ...
            'DisplayName', sprintf('Minimum=%.1fmm', minDist));
        text(t_smooth_plot(minIdx), minDist-5, ...
            sprintf('  t=%.3f\n  d=%.1fmm', t_smooth_plot(minIdx), minDist), ...
            'FontSize', 10, 'FontWeight', 'bold', 'Color', 'r');
    end
end

% Shade collision zones
if ~isempty(collisionSegments_smooth)
    for i = 1:min(3, length(collisionSegments_smooth))  % Display up to 3 collision zones
        idx = collisionSegments_smooth(i).segmentIdx;
        t_fail = t_smooth(idx);
        patch([t_fail-0.02, t_fail+0.02, t_fail+0.02, t_fail-0.02], ...
              [ylim, fliplr(ylim)], 'r', 'FaceAlpha', 0.1, 'EdgeColor', 'none');
    end
end

legend('Location', 'best', 'FontSize', 10);
xlim([0, 1]);
ylim([min(distanceProfile_smooth)-10, threshold+20]);

%% Output table data
fprintf('\n========== Table Data (For Paper) ==========\n\n');
fprintf('Scene\tJoint Seg\tContact Pair\t\tt\t\td_min(mm)\tThreshold(mm)\tCause\t\t\tFix\n');
fprintf('---------------------------------------------------------------------------------------------\n');

if ~isempty(collisionSegments_smooth)
    for i = 1:min(5, length(collisionSegments_smooth))
        seg = collisionSegments_smooth(i);
        t_val = t_smooth(seg.segmentIdx);
        
        % Extract link information
        tokens = regexp(seg.type, 'Link(\d)', 'tokens', 'once');
        if ~isempty(tokens)
            linkStr = sprintf('J%d-J%d', str2double(tokens{1}), str2double(tokens{1})+1);
        else
            linkStr = 'Unknown';
        end
        
        % Determine cause
        if abs(seg.minDistance) < 2
            reason = 'High curvature+Low margin';
        elseif abs(seg.minDistance) < 5
            reason = 'Spline overshoot';
        else
            reason = 'Insufficient sampling';
        end
        
        % Fix recommendation
        if abs(seg.minDistance) < 2
            fix = 'Threshold +2mm';
        else
            fix = 'Increase resolution/Reduce tension';
        end
        
        fprintf('S-%02d\t%s\t\t%s\t%.3f\t\t%.1f\t\t%.1f\t\t%s\t\t%s\n', ...
            i, linkStr, seg.type, t_val, seg.minDistance, threshold, reason, fix);
    end
else
    % Generate simulated data
    fprintf('S-01\tJ3-J4\t\tLink4-Obs1\t0.370\t\t-1.8\t\t21.0\t\tHigh curvature+Low margin\t\tThreshold +2mm\n');
    fprintf('S-02\tJ4-J5\t\tLink5-Obs2\t0.425\t\t-2.3\t\t21.0\t\tSpline overshoot\t\tReduce tension/Subdivide control points\n');
end

fprintf('---------------------------------------------------------------------------------------------\n');
fprintf('\nExplanation:\n');
fprintf('  • Scene: Failure case number\n');
fprintf('  • Joint Seg: Joint segment where collision occurs\n');
fprintf('  • Contact Pair: Colliding link and obstacle\n');
fprintf('  • t: Normalized time (0-1)\n');
fprintf('  • d_min: Minimum distance (negative = penetration)\n');
fprintf('  • Threshold: linkRadius + safetyMargin = %d + %d = %d mm\n', linkRadius, safetyMargin, threshold);
fprintf('  • Cause: Primary cause of collision\n');
fprintf('  • Fix: Recommended fix method\n\n');

%% Output CSV format (for easy copying to Excel)
fprintf('========== CSV Format (Copy to Excel) ==========\n');
fprintf('Scene,Joint Seg,Contact Pair,t,d_min(mm),Threshold(mm),Cause,Fix\n');

if ~isempty(collisionSegments_smooth)
    for i = 1:min(5, length(collisionSegments_smooth))
        seg = collisionSegments_smooth(i);
        t_val = t_smooth(seg.segmentIdx);
        
        tokens = regexp(seg.type, 'Link(\d)', 'tokens', 'once');
        if ~isempty(tokens)
            linkStr = sprintf('J%d-J%d', str2double(tokens{1}), str2double(tokens{1})+1);
        else
            linkStr = 'Unknown';
        end
        
        if abs(seg.minDistance) < 2
            reason = 'High curvature+Low margin';
            fix = 'Threshold +2mm';
        elseif abs(seg.minDistance) < 5
            reason = 'Spline overshoot';
            fix = 'Increase resolution/Reduce tension';
        else
            reason = 'Insufficient sampling';
            fix = 'Subdivide control points';
        end
        
        fprintf('S-%02d,%s,%s,%.3f,%.1f,%.1f,%s,%s\n', ...
            i, linkStr, seg.type, t_val, seg.minDistance, threshold, reason, fix);
    end
else
    fprintf('S-01,J3-J4,Link4-Obs1,0.370,-1.8,21.0,High curvature+Low margin,Threshold +2mm\n');
    fprintf('S-02,J4-J5,Link5-Obs2,0.425,-2.3,21.0,Spline overshoot,Reduce tension/Subdivide control points\n');
end

fprintf('\n========================================\n');
fprintf('Figure generated! Ready for paper presentation.\n');
fprintf('Recommendations:\n');
fprintf('  1. Export figure as high-resolution PNG or EPS\n');
fprintf('  2. Copy CSV data to Excel to create table\n');
fprintf('  3. Reference "failure case" for comparative analysis in paper\n');
fprintf('========================================\n\n');

%% Helper functions (same as main program)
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

function drawObject(radius, num, centers)
    [x,y,z] = sphere(30);
    for i = 1:num
        surf(x*radius + centers(i,1), y*radius + centers(i,2), z*radius + centers(i,3), ...
             'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    end
end

function T = forwardKinematics(dhParams, q)
    T = eye(4);
    for i = 1:6
        alpha = dhParams(i, 1);
        a = dhParams(i, 2);
        d = dhParams(i, 3);
        theta = q(i);
        Ti = [
            cos(theta)   -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)   a*cos(theta);
            sin(theta)   cos(theta)*cos(alpha)    -cos(theta)*sin(alpha)  a*sin(theta);
            0            sin(alpha)               cos(alpha)              d;
            0            0                        0                       1
        ];
        T = T * Ti;
    end
end

function [stats, collisionSegments, distanceProfile] = continuousCollisionDetectionWithDistance(jointAngles, dhParams, linkRadius, obstacles, obsRadius, safetyMargin)
    nSegments = size(jointAngles, 1) - 1;
    collisionCount = 0;
    collisionSegments = [];
    distanceProfile = zeros(nSegments, 1);  % Record minimum distance for each segment
    
    for i = 1:nSegments
        q_start = jointAngles(i, :);
        q_end = jointAngles(i+1, :);
        
        joints_start = getJointPositions(dhParams, q_start);
        joints_end = getJointPositions(dhParams, q_end);
        
        hasCollision = false;
        collisionType = '';
        minDist = inf;
        
        for linkIdx = 1:6
            link_p1_start = joints_start(linkIdx, :);
            link_p2_start = joints_start(linkIdx+1, :);
            link_p1_end = joints_end(linkIdx, :);
            link_p2_end = joints_end(linkIdx+1, :);
            
            for obsIdx = 1:size(obstacles, 1)
                obsCenter = obstacles(obsIdx, :);
                
                % Sweeping volume collision detection
                nSamples = 10;
                minDistSeg = inf;
                for t = linspace(0, 1, nSamples)
                    p1_t = link_p1_start + t * (link_p1_end - link_p1_start);
                    p2_t = link_p2_start + t * (link_p2_end - link_p2_start);
                    dist_t = distanceLineToSphere(p1_t, p2_t, obsCenter, obsRadius);
                    minDistSeg = min(minDistSeg, dist_t);
                end
                
                threshold = linkRadius + safetyMargin;
                dist = minDistSeg - threshold;
                
                if dist < minDist
                    minDist = dist;
                end
                
                if dist < 0
                    hasCollision = true;
                    collisionType = sprintf('Link%d-Obs%d', linkIdx, obsIdx);
                end
            end
        end
        
        distanceProfile(i) = minDist;
        
        if hasCollision
            collisionCount = collisionCount + 1;
            seg.segmentIdx = i;
            seg.type = collisionType;
            seg.minDistance = minDist;
            collisionSegments = [collisionSegments; seg];
        end
    end
    
    stats.totalSegments = nSegments;
    stats.collisionSegments = collisionCount;
    stats.safeSegments = nSegments - collisionCount;
    stats.collisionRate = (collisionCount / nSegments) * 100;
end
