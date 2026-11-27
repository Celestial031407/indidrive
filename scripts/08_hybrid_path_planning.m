%% Hybrid Path Planning Architecture for Indian Road Autonomous Driving
% This script implements a hybrid path planning architecture suitable for
% the challenging and unpredictable conditions of Indian roads.
% The architecture combines global routing, local reactive planning, and
% behavioral decision making.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Hybrid Planning Architecture Overview
% The hybrid planning architecture consists of three layers:
% 1. Global Planner: Route-based planning using navigational graphs
%    - Long-term route planning (hundreds of meters to kilometers)
%    - Uses topological map and global navigation
%    - Infrequent re-planning (every few seconds or when route invalid)
%
% 2. Local Planner: Reactive planning for immediate obstacle avoidance
%    - Short-term trajectory generation (10-50 meters ahead)
%    - High-frequency re-planning (every 100-200ms)
%    - Reactive to immediate obstacles and traffic conditions
% 3. Behavioral Layer: Decision making and maneuver selection
%    - High-level behavioral decisions (lane changing, turning, stopping)
%    - Interacts with both global and local planners
%    - Considers traffic rules, social norms, and strategic goals

%% Load Required Data
% Load predictions with uncertainty
predictionPath = fullfile(pwd, 'models', 'prediction', 'objectPredictionsWithUncertainty.mat');
if exist(predictionPath, 'file')
    load(predictionPath);
    fprintf('Loaded prediction data with uncertainty.\n');
else
    fprintf('Prediction data not found. Using placeholder.\n');
    predictions = struct();
end

% Load road boundary information
boundaryPath = fullfile(pwd, 'models', 'perception', 'roadBoundaries.mat');
if exist(boundaryPath, 'file')
    load(boundaryPath);
    fprintf('Loaded road boundary data.\n');
else
    fprintf('Road boundary data not found. Using placeholder.\n');
    roadBoundaries = struct();
end

% Load detection information
detectionPath = fullfile(pwd, 'models', 'perception', 'objectTracks.mat');
if exist(detectionPath, 'file')
    load(detectionPath);
    fprintf('Loaded detection data.\n');
else
    fprintf('Detection data not found.\n');
    detections = struct();
end

%% Global Planner: Route-Based Planning
% The global planner determines the overall route from start to goal
% using a topological graph representation of the road network.

% In a full implementation, this would use:
% - Road network graph from map data (OpenStreetMap, etc.)
% - Node: intersections, road segments
% - Edges: drivable paths between nodes
% - Algorithms: A*, Dijkstra's, or hierarchical path finders

% For demonstration, we'll create a simplified global planner

function globalPath = planGlobalRoute(startPose, goalPose, roadNetwork)
    % Plan a global route from start to goal using the road network

    % Inputs:
    %   startPose: [x y theta] start position and orientation
    %   goalPose: [x y theta] goal position and orientation
    %   roadNetwork: structure representing the road network graph

    % Output:
    %   globalPath: sequence of waypoints [x y] representing the route

    % Simplified implementation for demonstration
    % In practice, this would use graph search algorithms

    % For now, return a direct path (to be replaced by actual planner)
    globalPath = linspace(startPose(1:2), goalPose(1:2), 50)';  % Waypoints

    % Add some curvature to make it more realistic
    % Add sinusoidal perturbation to simulate following a road
    t = linspace(0, 2*pi, size(globalPath,1))';
    globalPath(:,1) = globalPath(:,1) + 0.5 * sin(t);  % X perturbation
    globalPath(:,2) = globalPath(:,2) + 0.3 * cos(2*t); % Y perturbation
end

% Example usage (would be called periodically or when route invalid)
% globalPath = planGlobalRoute(currentPose, goalPose, loadedRoadNetwork);

%% Local Planner: Reactive Trajectory Generation
% The local planner generates collision-free trajectories in the immediate
% vicinity of the vehicle, reacting to dynamic obstacles and road boundaries.

% Common local planning approaches for Indian roads:
% 1. Elastic Band / Deformable Spirals
% 2. Dynamic Window Approach (DWA)
% 3. Velocity Obstacles
% 4. Model Predictive Control (MPC)
% 5. Lattice Planners with collision checking
% 6. Potential Field Methods (with care for local minima)
% 7. Sampling-Based Methods (RRT*, PRM*) for complex scenarios

% For Indian roads with unpredictable agents, we recommend:
% - Adaptive MPC with uncertainty-aware cost functions
% - Or a lattice planner with extensive motion primitives
% - Combined with potential fields for reactive obstacle avoidance

function localTrajectory = planLocalTrajectory(currentState, globalPath, predictions, roadBoundaries, dt)
    % Plan a local trajectory that follows the global path while avoiding
    % obstacles and respecting road boundaries.

    % Inputs:
    %   currentState: [x y vx vy] current vehicle state
    %   globalPath: sequence of global waypoints
    %   predictions: predicted trajectories of surrounding objects
    %   roadBoundaries: detected road boundaries
    %   dt: time step

    % Output:
    %   localTrajectory: [x y theta v] planned trajectory

    % Simplified implementation using a basic follower with obstacle avoidance
    % In practice, this would be replaced by a sophisticated local planner

    % For demonstration, we'll implement a simple path following with
    % basic obstacle avoidance using potential fields

    % Parameters
    lookAheadDistance = 10;  % How far ahead to look on the path (m)
    wheelbase = 2.5;         % Vehicle wheelbase (m)
    maxSteer = deg2rad(30);  % Maximum steering angle (rad)

    % Find target point on global path
    [targetIndex, targetError] = findTargetOnPath(currentState(1:2), globalPath, lookAheadDistance);

    if isempty(targetIndex)
        % If we can't find a target point, stop
        localTrajectory = zeros(5, 4);  % [x y theta v] for 5 steps
        return;
    end

    % Get target point
    targetPoint = globalPath(targetIndex, :);

    % Calculate heading error to target point
    targetAngle = atan2(targetPoint(2) - currentState(2), targetPoint(1) - currentState(1));
    headingError = targetAngle - currentState(3);
    headingError = atan2(sin(headingError), cos(headingError));  // Normalize to [-pi, pi]

    % Calculate steering angle using pure pursuit
    lookaheadDist = sqrt(sum((targetPoint - currentState(1:2)).^2));
    if lookaheadDist > 0
        steeringAngle = 2 * wheelbase * sin(headingError) / lookaheadDist;
        steeringAngle = max(min(steeringAngle, maxSteer), -maxSteer);  // Clamp to limits
    else
        steeringAngle = 0;
    end

    % Simple obstacle avoidance using potential fields (conceptual)
    % In practice, this would be more sophisticated
    avoidanceSteering = calculateAvoidanceSteering(currentState, predictions, roadBoundaries);
    steeringAngle = steeringAngle + avoidanceSteering;
    steeringAngle = max(min(steeringAngle, maxSteer), -maxSteer);

    % Generate trajectory by simulating vehicle motion
    numSteps = 10;  % Number of steps in local trajectory
    localTrajectory = zeros(numSteps, 4);  % [x y theta v]

    % Initialize with current state
    localTrajectory(1, :) = [currentState(1), currentState(2), currentState(3), currentState(4)];

    % Simulate forward
    for step = 2:numSteps
        prevState = localTrajectory(step-1, :);

        % Simple bicycle model
        x = prevState(1);
        y = prevState(2);
        theta = prevState(3);
        v = prevState(4);

        % Update state
        xNew = x + v * cos(theta) * dt;
        yNew = y + v * sin(theta) * dt;
        thetaNew = theta + v * tan(steeringAngle) / wheelbase * dt;
        vNew = v;  // Assume constant speed for simplicity (would be controlled by longitudinal controller)

        localTrajectory(step, :) = [xNew yNew thetaNew vNew];
    end
end

function [targetIndex, targetError] = findTargetOnPath(currentPos, globalPath, lookaheadDist)
    % Find the point on the path that is lookaheadDist ahead of current position

    if isempty(globalPath)
        targetIndex = [];
        targetError = [];
        return;
    end

    % Find closest point on path to current position
    dists = sum((globalPath - currentPos).^2, 2);
    [~, closestIdx] = min(dists);

    % Look ahead from closest point
    pathDist = zeros(size(globalPath,1), 1);
    for i = closestIdx:size(globalPath,1)
        if i == closestIdx
            pathDist(i) = 0;
        else
            % Distance along path from closest point to current point
            segmentDists = sqrt(sum(diff(globalPath(closestIdx:i, :), 1, 1).^2, 2));
            pathDist(i) = sum(segmentDists);
        end

        if pathDist(i) >= lookaheadDist
            targetIndex = i;
            break;
        end
    end

    if isempty(targetIndex)
        % If lookahead distance extends beyond path, use last point
        targetIndex = size(globalPath,1);
    end

    % Calculate lateral error to path
    targetPoint = globalPath(targetIndex, :);
    targetError = abs((targetPoint(2) - currentPos(2)) * cos(targetPoint(1)) - ...
                     (targetPoint(1) - currentPos(1)) * sin(targetPoint(1)));
end

function avoidanceSteering = calculateAvoidanceSteering(currentState, predictions, roadBoundaries)
    % Calculate steering adjustment for obstacle avoidance using potential fields
    % This is a simplified conceptual implementation

    avoidanceSteering = 0;

    % Parameters
    influenceRadius = 5;  % meters
    repulsionStrength = 2.0;  % tuning parameter

    % Avoid other vehicles
    if ~isempty(predictions)
        for objID = fieldnames(predictions)
            objPred = predictions.(objID{1});

            % Consider current position and near-future positions
            % For simplicity, we'll use the first few predicted points
            numPointsToCheck = min(5, numel(objPred.Positions));
            for i = 1:numPointsToCheck
                objPos = objPred.Positions(i, :);
                dist = sqrt(sum((objPos - currentState(1:2)).^2));

                if dist < influenceRadius && dist > 0.1
                    % Repulsive force away from obstacle
                    angleToObj = atan2(objPos(2) - currentState(2), objPos(1) - currentState(1));
                    % Repulsive force is stronger when closer
                    forceMagnitude = repulsionStrength * (1/dist - 1/influenceRadius)^2;
                    forceMagnitude = max(forceMagnitude, 0);

                    % Convert to steering adjustment (simplified)
                    % This would need proper vehicle dynamics modeling
                    avoidanceSteering = avoidanceSteering + forceMagnitude * sin(angleToObj) * 0.1;
                end
            end
        end
    end

    % Avoid road boundaries (if too close)
    if isfield(roadBoundaries, 'leftBoundary') && ~isempty(roadBoundaries.leftBoundary)
        % Distance to left boundary
        leftDist = pointToLineDistance(currentState(1:2), roadBoundaries.leftBoundary);
        if leftDist < influenceRadius && leftDist > 0.1
            % Repulsive force away from left boundary
            % Assume left boundary is roughly vertical for simplicity
            avoidanceSteering = avoidanceSteering + repulsionStrength * (1/leftDist - 1/influenceRadius)^2 * 0.1;
        end
    end

    if isfield(roadBoundaries, 'rightBoundary') && ~isempty(roadBoundaries.rightBoundary)
        % Distance to right boundary
        rightDist = pointToLineDistance(currentState(1:2), roadBoundaries.rightBoundary);
        if rightDist < influenceRadius && rightDist > 0.1
            % Repulsive force away from right boundary
            avoidanceSteering = avoidanceSteering - repulsionStrength * (1/rightDist - 1/influenceRadius)^2 * 0.1;
        end
    end

    % Limit avoidance steering
    maxAvoidanceSteering = deg2rad(15);  // 15 degrees max avoidance
    avoidanceSteering = max(min(avoidanceSteering, maxAvoidanceSteering), -maxAvoidanceSteering);
end

function dist = pointToLineDistance(point, lineSegments)
    % Calculate minimum distance from point to a set of line segments
    if isempty(lineSegments)
        dist = inf;
        return;
    end

    minDist = inf;
    for i = 1:size(lineSegments, 1)
        % Line segment from (x1,y1) to (x2,y2)
        x1 = lineSegments(i,1);
        y1 = lineSegments(i,2);
        x2 = lineSegments(i,3);
        y2 = lineSegments(i,4);

        % Vector from point1 to point2
        dx = x2 - x1;
        dy = y2 - y1;

        % If line segment is actually a point
        if dx == 0 && dy == 0
            distToSegment = sqrt((point(1)-x1)^2 + (point(2)-y1)^2);
        else
            % Project point onto line
            t = ((point(1)-x1)*dx + (point(2)-y1)*dy) / (dx^2 + dy^2);
            t = max(0, min(1, t));  // Clamp to line segment

            % Closest point on segment
            closestX = x1 + t * dx;
            closestY = y1 + t * dy;

            % Distance to closest point
            distToSegment = sqrt((point(1)-closestX)^2 + (point(2)-closestY)^2);
        end

        minDist = min(minDist, distToSegment);
    end

    dist = minDist;
end

%% Behavioral Layer: Decision Making and Maneuver Selection
% The behavioral layer makes high-level decisions about what maneuvers to
% perform and when to trigger re-planning in the lower layers.

% Behavioral states might include:
% - FOLLOW_LANE: Normal lane following
% - CHANGE_LANE_LEFT: Preparing to change left lane
% - CHANGE_LANE_RIGHT: Preparing to change right lane
% - PREPARE_TURN_LEFT: Preparing to turn left at intersection
% - PREPARE_TURN_RIGHT: Preparing to turn right at intersection
% - STOP_FOR_OBSTACLE: Stopping due to obstacle ahead
% - YIELD: Yielding right of way
% - MERGE: Merging into traffic
% - NAVIGATE_INTERSECTION: Navigating through complex intersection
% - EMERGENCY_STOP: Emergency stopping

% Decisions are based on:
% - Current route from global planner
% - Predictions of other agents (with uncertainty)
% - Traffic rules and right-of-way
% - Social norms and driving conventions (especially important in India)
% - Urgency and safety considerations

function [behavioralCommand, replanTrigger] = makeBehavioralDecision(currentState, globalPath, predictions, roadBoundaries, goalPose)
    % Make high-level behavioral decisions based on current situation

    % Inputs:
    %   currentState: [x y vx vy] current vehicle state
    %   globalPath: sequence of global waypoints
    %   predictions: predicted trajectories of surrounding objects
    %   roadBoundaries: detected road boundaries
    %   goalPose: [x y theta] goal position and orientation

    % Outputs:
    %   behavioralCommand: structure containing behavioral instructions
    %   replanTrigger: boolean indicating if lower planners should re-plan

    % Initialize outputs
    behavioralCommand = struct(
        'Action', 'FOLLOW_LANE',
        'Priority', 'NORMAL',
        'Parameters', struct()
    );
    replanTrigger = false;

    % Check for goal proximity
    distToGoal = sqrt(sum((currentState(1:2) - goalPose(1:2)).^2));
    if distToGoal < 5  % Within 5 meters of goal
        behavioralCommand.Action = 'ARRIVE_AT_GOAL';
        behavioralCommand.Priority = 'HIGH';
        replanTrigger = true;
        return;
    end

    % Check for immediate collision risk (highest priority)
    collisionRisk = assessImmediateCollisionRisk(currentState, predictions, roadBoundaries);
    if collisionRisk > 0.8  % High collision risk
        behavioralCommand.Action = 'EMERGENCY_STOP';
        behavioralCommand.Priority = 'HIGH';
        replanTrigger = true;
        return;
    end

    % Check if we need to follow global path
    if isempty(globalPath) || size(globalPath,1) < 2
        behavioralCommand.Action = 'PATH_LOST';
        behavioralCommand.Priority = 'HIGH';
        replanTrigger = true;
        return;
    end

    % Check if we're far from the global path (might need re-planning)
    pathError = computePathError(currentState(1:2), globalPath);
    if pathError > 10  % More than 10 meters off path
        behavioralCommand.Action = 'RECOVER_PATH';
        behavioralCommand.Priority = 'MEDIUM';
        replanTrigger = true;
        return;
    end

    % Check for turn requirements based on global path
    [turnRequired, turnDirection] = checkUpcomingTurn(currentState, globalPath, 15);  % Look 15m ahead
    if turnRequired
        if strcmp(turnDirection, 'LEFT')
            behavioralCommand.Action = 'PREPARE_TURN_LEFT';
        else
            behavioralCommand.Action = 'PREPARE_TURN_RIGHT';
        end
        behavioralCommand.Priority = 'MEDIUM';
        replanTrigger = true;
        return;
    end

    % Check for lane change opportunities or requirements
    [laneChangeNeeded, laneChangeDirection] = assessLaneChangeNeed(currentState, predictions, roadBoundaries, globalPath);
    if laneChangeNeeded
        if strcmp(laneChangeDirection, 'LEFT')
            behavioralCommand.Action = 'CHANGE_LANE_LEFT';
        else
            behavioralCommand.Action = 'CHANGE_LANE_RIGHT';
        end
        behavioralCommand.Priority = 'LOW';  // Lane changes are normal
        replanTrigger = true;
        return;
    end

    % Default to following lane
    behavioralCommand.Action = 'FOLLOW_LANE';
    behavioralCommand.Priority = 'NORMAL';
    replanTrigger = false;
end

function risk = assessImmediateCollisionRisk(currentState, predictions, roadBoundaries)
    % Assess the risk of immediate collision
    % Returns a value between 0 (no risk) and 1 (certain collision)

    risk = 0;

    % Time to collision threshold
    ttcThreshold = 2.0;  // seconds

    % Check predictions of other objects
    if ~isempty(predictions)
        for objID = fieldnames(predictions)
            objPred = predictions.(objID{1});

            % Check near-term predictions (next 1-2 seconds)
            numSteps = min(10, numel(objPred.Timestamps));  // Assuming 0.1s steps
            for i = 2:numSteps  // Skip current time
                objState = [objPred.Positions(i,:) objPred.Velocities(i,:)];
                ttc = computeTimeToCollision(currentState, objState, 0.1*(i-1));
                if ttc > 0 && ttc < ttcThreshold
                    % Risk increases as TTC decreases
                    risk = max(risk, 1 - ttc/ttcThreshold);
                end
            end
        end
    end

    % Also consider stationary obstacles from road boundaries if we're heading off road
    % This would be more complex in a full implementation

    risk = min(risk, 1);  // Cap at 1
end

function ttc = computeTimeToCollision(state1, state2, dt)
    % Compute time to collision between two moving points
    % Simplified implementation assuming constant velocity

    pos1 = state1(1:2);
    vel1 = state1(3:4);
    pos2 = state2(1:2);
    vel2 = state2(3:4);

    % Relative position and velocity
    relPos = pos2 - pos1;
    relVel = vel2 - vel1;

    % Time to closest approach: tca = -(relPos·relVel) / (relVel·relVel)
    relVelSq = sum(relVel.^2);
    if relVelSq < 1e-6  // Almost stationary relative to each other
        if norm(relPos) < 1.0  // Already very close
            ttc = 0;
        else
            ttc = inf;  // Will never collide if not moving toward each other
        end
        return;
    end

    tca = -dot(relPos, relVel) / relVelSq;

    if tca < 0
        % Closest approach happened in the past
        ttc = inf;
    else
        % Position at time of closest approach
        pos1AtTca = pos1 + vel1 * tca;
        pos2AtTca = pos2 + vel2 * tca;
        distAtTca = norm(pos2AtTca - pos1AtTca);

        % If distance at closest approach is less than collision threshold
        collisionThreshold = 1.0;  // meters
        if distAtTca < collisionThreshold
            ttc = tca;
        else
            ttc = inf;  // Will not collide
        end
    end
end

function pathError = computePathError(currentPos, globalPath)
    % Compute lateral error from current position to the global path
    if isempty(globalPath)
        pathError = inf;
        return;
    end

    % Find closest point on path
    dists = sum((globalPath - currentPos).^2, 2);
    [~, idx] = min(dists);
    closestPoint = globalPath(idx, :);

    % Calculate perpendicular distance
    if idx > 1 && idx < size(globalPath,1)
        % Point is in middle of path - use perpendicular distance
        prevPoint = globalPath(idx-1, :);
        nextPoint = globalPath(idx+1, :);
        pathDir = nextPoint - prevPoint;
        pathDir = pathDir / norm(pathDir);  // Normalize

        % Vector from closest point to current position
        toCurrent = currentPos - closestPoint;

        % Perpendicular distance is magnitude of cross product
        % In 2D: |ax*by - ay*bx| where a=pathDir, b=toCurrent
        pathError = abs(pathDir(1)*toCurrent(2) - pathDir(2)*toCurrent(1));
    else
        % Point is near end - use Euclidean distance to closest point
        pathError = norm(currentPos - closestPoint);
    end
end

function [turnRequired, turnDirection] = checkUpcomingTurn(currentState, globalPath, lookaheadDistance)
    % Check if there's a turn required in the near future based on global path

    turnRequired = false;
    turnDirection = 'NONE';

    if isempty(globalPath) || size(globalPath,1) < 3
        return;
    end

    % Look ahead along the path
    [targetIdx, ~] = findTargetOnPath(currentState(1:2), globalPath, lookaheadDistance);

    if isempty(targetIdx) || targetIdx < 3
        return;
    end

    % Get points before, at, and ahead of target point
    ptBefore = globalPath(targetIdx-2, :);
    ptAt = globalPath(targetIdx-1, :);
    ptAhead = globalPath(targetIdx, :);

    % Calculate directions of path segments
    dir1 = ptAt - ptBefore;
    dir2 = ptAhead - ptAt;

    % Normalize directions
    dir1 = dir1 / norm(dir1);
    dir2 = dir2 / norm(dir2);

    % Calculate turn angle (cross product gives signed angle in 2D)
    turnAngle = atan2(dir1(1)*dir2(2) - dir1(2)*dir2(1), dot(dir1, dir2));

    % Define threshold for considering it a turn
    turnThreshold = deg2rad(20);  // 20 degrees

    if abs(turnAngle) > turnThreshold
        turnRequired = true;
        if turnAngle > 0
            turnDirection = 'LEFT';  // Positive angle = left turn in standard coordinates
        else
            turnDirection = 'RIGHT';
        end
    end
end

function [laneChangeNeeded, laneChangeDirection] = assessLaneChangeNeed(currentState, predictions, roadBoundaries, globalPath)
    % Assess whether a lane change is needed or beneficial

    laneChangeNeeded = false;
    laneChangeDirection = 'NONE';

    % This is a complex decision that would consider:
    % 1. Is current lane blocked or obstructed?
    % 2. Is target lane clear and advantageous?
    % 3. Are we preparing for a turn that requires lane positioning?
    % 4. Are there speed or efficiency gains?
    % 5. What are the risks and social costs?

    % For demonstration, we'll implement a simplified version

    % Check if we're significantly slower than traffic ahead and can overtake
    [isBlocked, blockageType] = assessLaneBlockage(currentState, predictions, roadBoundaries, globalPath);

    if isBlocked
        % Try to find an alternative lane
        [canChangeLeft, leftBenefit] = assessLaneChangeFeasibility(currentState, predictions, roadBoundaries, 'LEFT');
        [canChangeRight, rightBenefit] = assessLaneChangeFeasibility(currentState, predictions, roadBoundaries, 'RIGHT');

        if canChangeLeft && leftBenefit > 0.5
            laneChangeNeeded = true;
            laneChangeDirection = 'LEFT';
        elseif canChangeRight && rightBenefit > 0.5
            laneChangeNeeded = true;
            laneChangeDirection = 'RIGHT';
        end
    end

    % Also check for turn preparation
    [turnRequired, turnDirection] = checkUpcomingTurn(currentState, globalPath, 20);  // Look further ahead for turns
    if turnRequired
        % For left turns, we should be in left lane; for right turns, in right lane
        currentLane = estimateCurrentLane(currentState, roadBoundaries);
        targetLane = turnDirection;  // Simplified mapping

        if strcmp(currentLane, targetLane) ~= 1  // Not in correct lane for turn
            laneChangeNeeded = true;
            laneChangeDirection = turnDirection;
        end
    end
end

function [isBlocked, blockageType] = assessLaneBlockage(currentState, predictions, roadBoundaries, globalPath)
    % Assess whether the current lane is blocked ahead

    isBlocked = false;
    blockageType = 'NONE';

    % Look ahead in our lane for obstacles
    lookaheadDistance = 20;  // meters
    lookaheadTime = 3.0;     // seconds

    % Define our current lane (simplified)
    currentLane = estimateCurrentLane(currentState, roadBoundaries);

    % Check predictions for objects in our lane ahead
    if ~isempty(predictions)
        for objID = fieldnames(predictions)
            objPred = predictions.(objID{1});

            % Check future positions
            numSteps = min(20, numel(objPred.Timestamps));  // Look ahead 2 seconds
            for i = 2:numSteps  // Skip current time
                % Time at this prediction step
                predTime = objPred.Timestamps(i) - objPred.Timestamps(1);
                if predTime > lookaheadTime
                    break;
                end

                objState = [objPred.Positions(i,:) objPred.Velocities(i,:)];

                % Simple check: is object ahead and in our general vicinity?
                % In reality, would need proper lane assignment
                relPos = objPred.Positions(i,:) - currentState(1:2);
                if relPos(1) > 0 && abs(relPos(2)) < 3  // Ahead and within 3 meters laterally
                    % Estimate which lane the object is in
                    objLane = estimateLaneFromPosition(objPred.Positions(i,:), roadBoundaries);

                    if strcmp(objLane, currentLane) == 1  // Same lane
                        isBlocked = true;
                        blockageType = objPred.Class{1};
                        return;
                    end
                end
            end
        end
    end
end

function [canChange, benefit] = assessLaneChangeFeasibility(currentState, predictions, roadBoundaries, direction)
    % Assess whether changing to the specified direction is feasible and beneficial

    canChange = false;
    benefit = 0;

    % Check if target lane exists and is accessible
    if strcmp(direction, 'LEFT')
        % Check left boundary and adjacent lane
        if isfield(roadBoundaries, 'leftBoundary') && ~isempty(roadBoundaries.leftBoundary)
            % In a full implementation, would check if there's actually a lane to the left
            % For now, assume there is if we're not already at the extreme left
            lanePosition = estimateLanePosition(currentState, roadBoundaries);
            if lanePosition > 0.1  // Not already at far left
                canChange = true;
            end
        end
    elseif strcmp(direction, 'RIGHT')
        % Check right boundary
        if isfield(roadBoundaries, 'rightBoundary') && ~isempty(roadBoundaries.rightBoundary)
            lanePosition = estimateLanePosition(currentState, roadBoundaries);
            if lanePosition < 0.9  // Not already at far right
                canChange = true;
            end
        end
    end

    if canChange
        % Assess benefit: is target lane faster or less obstructed?
        % This would require analyzing traffic in target lane
        % For simplicity, we'll assume some benefit if we can change
        benefit = 0.5;  // Placeholder
    end
end

function lane = estimateCurrentLane(currentState, roadBoundaries)
    % Estimate which lane the vehicle is currently in
    % Returns: 'LEFT', 'CENTER', 'RIGHT' or similar

    if isempty(roadBoundaries)
        lane = 'UNKNOWN';
        return;
    end

    % Simplified lane estimation based on position between boundaries
    if isfield(roadBoundaries, 'leftBoundary') && isfield(roadBoundaries, 'rightBoundary')
        % Calculate distance to left and right boundaries
        leftDist = pointToLineDistance(currentState(1:2), roadBoundaries.leftBoundary);
        rightDist = pointToLineDistance(currentState(1:2), roadBoundaries.rightBoundary);

        % Normalize position between boundaries (0 = left, 1 = right)
        totalDist = leftDist + rightDist;
        if totalDist > 0
            lanePosition = rightDist / totalDist;

            if lanePosition < 0.33
                lane = 'LEFT';
            elseif lanePosition < 0.67
                lane = 'CENTER';
            else
                lane = 'RIGHT';
            end
        else
            lane = 'CENTER';  // Default if we can't measure
        end
    elseif isfield(roadBoundaries, 'leftBoundary')
        % Only left boundary detected
        leftDist = pointToLineDistance(currentState(1:2), roadBoundaries.leftBoundary);
        if leftDist < 2  % Close to left boundary
            lane = 'LEFT';
        else
            lane = 'CENTER_OR_RIGHT';  // Unable to distinguish
        end
    elseif isfield(roadBoundaries, 'rightBoundary')
        % Only right boundary detected
        rightDist = pointToLineDistance(currentState(1:2), roadBoundaries.rightBoundary);
        if rightDist < 2  % Close to right boundary
            lane = 'RIGHT';
        else
            lane = 'CENTER_OR_LEFT';  // Unable to distinguish
        end
    else
        lane = 'UNKNOWN';  // No boundaries detected
    end
end

function lane = estimateLaneFromPosition(position, roadBoundaries)
    % Estimate which lane a given position is in
    % Similar to estimateCurrentLane but for arbitrary position

    lane = estimateCurrentLane(position, roadBoundaries);
end

function lanePosition = estimateLanePosition(currentState, roadBoundaries)
    % Estimate lateral position within the lane as a normalized value
    % 0 = left boundary, 1 = right boundary

    if isempty(roadBoundaries) || ~isfield(roadBoundaries, 'leftBoundary') || ~isfield(roadBoundaries, 'rightBoundary')
        lanePosition = 0.5;  // Default to center
        return;
    end

    leftDist = pointToLineDistance(currentState(1:2), roadBoundaries.leftBoundary);
    rightDist = pointToLineDistance(currentState(1:2), roadBoundaries.rightBoundary);
    totalDist = leftDist + rightDist;

    if totalDist > 0
        lanePosition = rightDist / totalDist;
    else
        lanePosition = 0.5;  // Default
    end
end

%% Integration Example: How the Planners Work Together
% This section demonstrates how the three layers interact in practice

function [finalTrajectory, behavioralCommand] = hybridPlanningCycle(currentState, goalPose, globalPlannerInput, predictionData, roadBoundaryData)
    % Execute one cycle of the hybrid planning architecture

    % 1. Behavioral Layer: Make high-level decisions
    [behavioralCommand, replanGlobal] = makeBehavioralDecision(currentState, globalPlannerInput.globalPath, predictionData, roadBoundaryData, goalPose);

    % 2. Global Planner: Re-plan route if triggered by behavioral layer
    if replanGlobal
        globalPath = planGlobalRoute(currentState(1:3), goalPose, globalPlannerInput.roadNetwork);
        globalPlannerInput.globalPath = globalPath;
    else
        globalPath = globalPlannerInput.globalPath;
    end

    % 3. Local Planner: Generate trajectory based on global path and current conditions
    localTrajectory = planLocalTrajectory(currentState, globalPath, predictionData, roadBoundaryData, 0.1);

    % 4. Apply behavioral modifications to local trajectory
    % For example, if preparing for a lane change, modify the trajectory accordingly
    finalTrajectory = applyBehavioralModifiers(localTrajectory, behavioralCommand, predictionData, roadBoundaryData);

    % 5. Determine if re-planning is needed at different levels
    replanTrigger = replanGlobal || shouldReplanLocal(localTrajectory, predictionData, roadBoundaryData);

    finalTrajectory = finalTrajectory;
end

function shouldReplanLocal(localTrajectory, predictionData, roadBoundaryData)
    % Determine if the local planner should re-plan based on changing conditions
    % This would check for significant changes in predictions or road boundaries
    % For simplicity, we'll return true periodically
    return rand < 0.2;  // 20% chance to trigger re-plan (for demonstration)
end

function modifiedTraj = applyBehavioralModifiers(traj, behavioralCmd, predictions, roadBoundaries)
    % Modify the local trajectory based on behavioral commands
    % For example:
    % - For lane changes: shift trajectory toward target lane
    % - For turns: adjust path to approach turn correctly
    % - For stopping: ensure trajectory ends in stop

    % For demonstration, we'll just return the original trajectory
    % In a full implementation, this would modify the trajectory based on the command
    modifiedTraj = traj;
end

%% Save Planning Architecture Description
% Save a description of the planning architecture for documentation
planningArchitecture = struct(
    'GlobalPlanner', struct(
        'Algorithm', 'Graph-based A* or Dijkstra',
        'Input', 'Road network graph, start/goal poses',
        'Output', 'Sequence of waypoints',
        'ReplanFrequency', 'Low (every few seconds or when invalid)',
        'Horizon', 'Long (hundreds of meters to kilometers)'
    ),
    'LocalPlanner', struct(
        'Algorithm', 'Adaptive MPC or Lattice Planner with potential fields',
        'Input', 'Current state, global waypoints, predictions, road boundaries',
        'Output', 'Local collision-free trajectory',
        'ReplanFrequency', 'High (every 100-200ms)',
        'Horizon', 'Short (10-50 meters)'
    ),
    'BehavioralLayer', struct(
        'Algorithm', 'Finite State Machine with priority-based arbitration',
        'Input', 'Current state, global path, predictions, road boundaries, goal',
        'Output', 'Behavioral command and re-plan triggers',
        'Frequency', 'Medium (every 500ms)',
        'Functions', 'Route following, lane changing, turning, stopping, yielding'
    )
);

save(fullfile(pwd, 'models', 'planning', 'hybridPlanningArchitecture.mat'), 'planningArchitecture');
fprintf('Hybrid path planning architecture design complete. Description saved to models/planning/hybridPlanningArchitecture.mat\n');

%% Notes for Implementation in Indian Road Conditions
% 1. Global Planner:
%    - Should integrate with map data that includes informal roads
%    - Need to handle constantly changing road conditions (construction, encroachments)
%    - Consider using hierarchical planning for large environments
%
% 2. Local Planner:
%    - Must handle high agent density and unpredictable behavior
%    - Should incorporate uncertainty from prediction system
%    - Need aggressive obstacle avoidance for sudden maneuvers common in India
%    - Consider using control barrier functions (CBFs) for safety guarantees
%
% 3. Behavioral Layer:
%    - Critical for Indian roads where formal rules are often ignored
%    - Must understand and predict informal traffic behaviors
%    - Should incorporate local driving customs and heuristics
%    - Need to handle right-of-way negotiations at uncontrolled intersections
%    - Should model "give and take" behavior prevalent in Indian traffic
%
% 4. Integration Challenges:
%    - Ensuring smooth handoff between planners at different time scales
%    - Managing computational load of running multiple planners
%    - Handling conflicts between layers (e.g., global planner wants to go straight, but local planner sees obstacle)
%    - Maintaining safety guarantees despite unpredictable environment
%
% 5. India-Specific Considerations:
%    - Frequent lane sharing and straddling
%    - High prevalence of two-wheelers mixing with four-wheelers
%    - Pedestrians walking on roads due to lack of sidewalks
%    - Animals on roads requiring sudden stops
%    - Construction zones with constantly changing layouts
%    - Poor road conditions requiring reduced speed and careful navigation
%    - Night driving with poor lighting and unpredictable behavior