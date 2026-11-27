%% Adaptive Path Planning Algorithms for Indian Road Conditions
% This script implements various adaptive path planning algorithms suitable
% for the challenging and unstructured environment of Indian roads.
% It includes Hybrid A*, RRT* variants, potential field methods, and lattice planners.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Overview of Adaptive Path Planning for Indian Roads
% Indian road conditions require path planning algorithms that can handle:
% 1. Missing or unclear lane markings
% 2. High density of mixed traffic (vehicles, pedestrians, animals, etc.)
% 3. Unpredictable behavior of road users
% 4. Informal traffic patterns and right-of-way negotiations
% 5. Dynamic obstacles and changing road conditions
% 6. Non-standard vehicle types (autorickshaws, pushcarts, etc.)
% 7. Poor road surface conditions (potholes, uneven surfaces)

% The algorithms implemented here are designed to be adaptive:
% - They can switch between different strategies based on environmental conditions
% - They incorporate uncertainty from the prediction system
% - They can handle both structured and unstructured environments
% - They are computationally efficient enough for real-time use

%% Load Required Data
% Load predictions with uncertainty
predictionPath = fullfile(pwd, 'models', 'prediction', 'objectPredictionsWithUncertainty.mat');
if exist(predictionPath, 'file')
    load(predictionPath);
    fprintf('Loaded prediction data with uncertainty.\n');
else
    fprintf('Warning: Prediction data not found. Using placeholder.\n');
    predictions = createPlaceholderPredictions();
end

% Load road boundary information
boundaryPath = fullfile(pwd, 'models', 'perception', 'roadBoundaries.mat');
if exist(boundaryPath, 'file')
    load(boundaryPath);
    fprintf('Loaded road boundary data.\n');
else
    fprintf('Warning: Road boundary data not found. Using placeholder.\n');
    roadBoundaries = createPlaceholderBoundaries();
end

% Load current vehicle state (would come from localization system)
currentState = [0 0 0 5];  % [x y vx vy] - starting at origin, 5 m/s forward

% Define goal state (example)
goalState = [100 50 0 0];  % [x y vx vy] - goal at (100, 50)

%% Algorithm 1: Hybrid A* for Structured Environments
% Hybrid A* is effective in structured environments where the vehicle
% motion is constrained to drivable paths. It combines discrete graph search
% with continuous state-space exploration.

function [path, cost] = hybridAStarPlanner(startState, goalState, occupancyMap, vehicleParams)
    % Hybrid A* path planner
    %
    % Inputs:
    %   startState: [x y theta] start pose
    %   goalState: [x y theta] goal pose
    %   occupancyMap: binary map where 1 = obstacle, 0 = free space
    %   vehicleParams: vehicle dimensions and motion constraints
    %
    % Outputs:
    %   path: sequence of poses [x y theta] representing the path
    %   cost: total cost of the path

    % Simplified implementation for demonstration
    % A real implementation would:
    % 1. Discretize the state space
    % 2. Use motion primitives for vehicle movement
    % 3. Apply Reeds-Shepp curves for state connections
    % 4. Use heuristics to guide the search

    % For demonstration, we'll create a simplified version
    fprintf('Running Hybrid A* planner...\n');

    % Create a simple grid-based approximation
    mapSize = size(occupancyMap);
    resolution = 0.5;  % meters per cell

    % Convert world coordinates to grid coordinates
    startGrid = worldToGrid(startState(1:2), resolution, mapSize);
    goalGrid = worldToGrid(goalState(1:2), resolution, mapSize);

    % Simple A* on grid (ignoring orientation for simplicity)
    [gridPath, gridCost] = astarGrid(startGrid, goalGrid, occupancyMap);

    % Convert back to world coordinates
    if ~isempty(gridPath)
        path = zeros(size(gridPath,1), 3);
        for i = 1:size(gridPath,1)
            [wx, wy] = gridToWorld(gridPath(i,:), resolution, mapSize);
            % Approximate orientation based on path direction
            if i < size(gridPath,1)
                theta = atan2(gridPath(i+1,2) - gridPath(i,2), gridPath(i+1,1) - gridPath(i,1));
            else
                theta = goalState(3);
            end
            path(i,:) = [wx wy theta];
        end
        cost = gridCost * resolution;
    else
        path = [];
        cost = inf;
    end
end

%% Algorithm 2: RRT* Variants for Unstructured Spaces
% Rapidly-exploring Random Tree Star (RRT*) is effective in unstructured
% environments where traditional grid-based methods struggle.

function [path, cost] = rrtStarPlanner(startState, goalState, obstacleList, vehicleParams, maxIterations)
    % RRT* path planner
    %
    % Inputs:
    %   startState: [x y theta] start pose
    %   goalState: [x y theta] goal pose
    %   obstacleList: list of obstacles (each as [x y radius] for circles or polygons)
    %   vehicleParams: vehicle dimensions and motion constraints
    %   maxIterations: maximum number of iterations
    %
    % Outputs:
    %   path: sequence of poses [x y theta] representing the path
    %   cost: total cost of the path

    fprintf('Running RRT* planner...\n');

    % Initialize tree
    Tree.Nodes = {startState};
    Tree.Parent = {0};  % Root node has no parent
    Tree.Cost = {0};

    goalReached = false;
    goalNode = [];

    for iter = 1:maxIterations
        % Sample random state
        if rand < 0.1  % 10% chance to sample goal (goal biasing)
            randState = goalState(1:3);  // [x y theta]
        else
            randState = sampleFreeState();
        end

        % Find nearest neighbor in tree
        [minDist, nearestIdx] = findNearestNeighbor(Tree.Nodes, randState(1:2));
        nearestState = Tree.Nodes{nearestIdx};

        % Steer from nearest state toward random state
        newState = steer(nearestState, randState, vehicleParams);

        % Check if path is collision-free
        if isPathCollisionFree(nearestState, newState, obstacleList, vehicleParams)
            % Add new node to tree
            Tree.Nodes{end+1} = newState;
            newIdx = numel(Tree.Nodes);

            % Calculate cost to reach new node
            parentCost = Tree.Cost{nearestIdx};
            edgeCost = calculateMotionCost(nearestState, newState, vehicleParams);
            Tree.Cost{newIdx} = parentCost + edgeCost;
            Tree.Parent{newIdx} = nearestIdx;

            % Rewire tree to improve paths
            [Tree.Nodes, Tree.Parent, Tree.Cost] = rewireTree(Tree, newIdx, vehicleParams, obstacleList);

            % Check if goal is reached
            if norm(newState(1:2) - goalState(1:2)) < 1.0 && angleDiff(newState(3), goalState(3)) < deg2rad(10)
                goalReached = true;
                goalNode = newIdx;
                break;
            end
        end
    end

    % Extract path if goal was reached
    if goalReached
        [path, cost] = extractPathFromTree(Tree, goalNode);
    else
        % Return best path to point closest to goal
        [~, bestIdx] = min(cellfun(@(state) norm(state(1:2) - goalState(1:2)), Tree.Nodes));
        [path, cost] = extractPathFromTree(Tree, bestIdx);
    end
end

%% Algorithm 3: Potential Field Methods for Dense Obstacle Environments
% Potential field methods treat the robot as a particle moving under the
% influence of an artificial potential field - attractive to goal and repulsive from obstacles.

function [path, cost] = potentialFieldPlanner(startState, goalState, obstacleList, vehicleParams, dt, maxSteps)
    % Potential field path planner
    %
    % Inputs:
    %   startState: [x y theta v] start state (including velocity)
    %   goalState: [x y theta v] goal state
    %   obstacleList: list of obstacles
    %   vehicleParams: vehicle parameters
    %   dt: time step
    %   maxSteps: maximum number of steps
    %
    % Outputs:
    %   path: sequence of states [x y theta v]
    %   cost: total cost (path length + control effort)

    fprintf('Running potential field planner...\n');

    % Parameters
    k_att = 1.0;   % Attractive gain
    k_rep = 100.0; % Repulsive gain
    repulsionThreshold = 5.0; % Distance at which repulsion starts

    % Initialize path
    path = zeros(maxSteps+1, 4);  % [x y theta v]
    path(1,:) = startState;

    currentState = startState;
    totalCost = 0;

    for step = 2:maxSteps+1
        % Calculate attractive force toward goal
        goalPos = goalState(1:2);
        currentPos = currentState(1:2);
        toGoal = goalPos - currentPos;
        distToGoal = norm(toGoal);

        if distToGoal > 0.1
            attForce = k_att * toGoal / distToGoal;
        else
            attForce = [0 0];
        end

        % Calculate repulsive force from obstacles
        repForce = [0 0];
        if ~isempty(obstacleList)
            for i = 1:size(obstacleList,1)
                obsPos = obstacleList(i,1:2);
                toObs = currentPos - obsPos;
                distToObs = norm(toObs);

                if distToObs > 0 && distToObs < repulsionThreshold
                    % Repulsive force inversely proportional to distance
                    repForce = repForce + k_rep * (1/distToObs - 1/repulsionThreshold) * toObs / (distToObs^3);
                end
            end
        end

        % Combine forces
        totalForce = attForce + repForce;

        % Convert force to acceleration (simplified)
        mass = 1000;  % kg
        acceleration = totalForce / mass;

        % Update velocity (simple integration)
        currentState(3:4) = currentState(3:4) + acceleration * dt;

        % Limit velocity
        speed = norm(currentState(3:4));
        maxSpeed = 10;  % m/s
        if speed > maxSpeed
            currentState(3:4) = currentState(3:4) * (maxSpeed / speed);
        end

        % Update position
        currentState(1:2) = currentState(1:2) + currentState(3:4) * dt;

        % Store state
        path(step,:) = currentState;

        % Calculate step cost (distance + control effort)
        stepCost = norm(currentState(1:2) - path(step-1,1:2)) + 0.1 * norm(acceleration);
        totalCost = totalCost + stepCost;

        % Check if goal reached
        if norm(currentState(1:2) - goalState(1:2)) < 0.5
            path = path(1:step,:);  % Trim unused steps
            break;
        end
    end

    cost = totalCost;
end

%% Algorithm 4: Lattice Planners for Smooth Trajectory Generation
% Lattice planners precompute a set of motion primitives (a lattice) and
% search through combinations of these primitives to find optimal paths.

function [path, cost] = latticePlanner(startState, goalState, obstacleMap, vehicleParams, lattice)
    % Lattice planner
    %
    % Inputs:
    %   startState: [x y theta] start pose
    %   goalState: [x y theta] goal pose
    %   obstacleMap: map of obstacles
    %   vehicleParams: vehicle parameters
    %   lattice: set of precomputed motion primitives
    %
    % Outputs:
    %   path: sequence of poses [x y theta]
    %   cost: total cost

    fprintf('Running lattice planner...\n');

    % In a full implementation, this would:
    % 1. Discretize the state space into a lattice
    % 2. Use motion primitives to connect lattice points
    % 3. Apply search algorithms (like A*) over the lattice

    % For demonstration, we'll create a simplified lattice approach

    % Create a simple 2D grid lattice
    mapSize = size(obstacleMap);
    resolution = 1.0;  % meters per cell

    % Convert to grid coordinates
    startGrid = worldToGrid(startState(1:2), resolution, mapSize);
    goalGrid = worldToGrid(goalState(1:2), resolution, mapSize);

    % Define simple motion primitives (4-connected grid)
    motions = [1 0; -1 0; 0 1; 0 -1; 1 1; 1 -1; -1 1; -1 -1];  % 8-connected
    motionCosts = ones(size(motions,1),1);
    motionCosts(5:8,:) = sqrt(2);  % Diagonal motions cost more

    % A* search on lattice
    [gridPath, gridCost] = astarLattice(startGrid, goalGrid, obstacleMap, motions, motionCosts);

    % Convert path to world coordinates and add orientation
    if ~isempty(gridPath)
        path = zeros(size(gridPath,1), 3);
        for i = 1:size(gridPath,1)
            [wx, wy] = gridToWorld(gridPath(i,:), resolution, mapSize);
            % Calculate orientation based on path direction
            if i < size(gridPath,1)
                theta = atan2(gridPath(i+1,2) - gridPath(i,2), gridPath(i+1,1) - gridPath(i,1));
            elseif i > 1
                theta = atan2(gridPath(i,2) - gridPath(i-1,2), gridPath(i,1) - gridPath(i-1,1));
            else
                theta = startState(3);
            end
            path(i,:) = [wx wy theta];
        end
        cost = gridCost * resolution;
    else
        path = [];
        cost = inf;
    end
end

%% Adaptive Strategy Selection
% The key to handling Indian road conditions is adapting the planning
% strategy based on the current environmental conditions.

function [selectedAlgorithm, params] = selectPlanningStrategy(environmentType, density, uncertaintyLevel, structuredness)
    % Select the appropriate planning strategy based on environmental conditions
    %
    % Inputs:
    %   environmentType: 'urban', 'rural', 'highway', 'market', etc.
    %   density: traffic density (low, medium, high)
    %   uncertaintyLevel: level of unpredictability in agent behavior (low, medium, high)
    %   structuredness: how structured the road environment is (low, medium, high)
    %
    % Outputs:
    %   selectedAlgorithm: name of algorithm to use
    %   params: parameters for the selected algorithm

    % Decision logic for Indian road conditions
    if strcmp(environmentType, 'market') || strcmp(environmentType, 'dense_urban')
        % High density, unstructured environment - potential field or RRT*
        if uncertaintyLevel == 'high'
            selectedAlgorithm = 'RRT*';
            params.MaxIterations = 2000;
        else
            selectedAlgorithm = 'Potential Field';
            params.dt = 0.05;  % Smaller time step for responsiveness
        end
    elseif strcmp(environmentType, 'village_road') || ~(structuredness > 0.5)
        % Unstructured environment - RRT* preferred
        selectedAlgorithm = 'RRT*';
        params.MaxIterations = 1500;
    elseif density == 'high' && uncertaintyLevel == 'medium'
        % High density but somewhat predictable - lattice planner
        selectedAlgorithm = 'Lattice Planner';
    else
        % Default to Hybrid A* for structured environments
        selectedAlgorithm = 'Hybrid A*';
    end
end

%% Main Adaptive Planning Demonstration
% Demonstrate how the adaptive planner would work in different Indian road scenarios

fprintf('=== Adaptive Path Planning for Indian Road Conditions ===\n\n');

% Scenario 1: Unmarked village road
fprintf('Scenario 1: Unmarked Village Road\n');
envType = 'village_road';
density = 'low';
uncertainty = 'medium';
structuredness = 0.3;  // Low due to lack of markings
[algo1, params1] = selectPlanningStrategy(envType, density, uncertainty, structuredness);
fprintf('Environment: %s, Density: %s, Uncertainty: %s, Structuredness: %.2f\n', envType, density, uncertainty, structuredness);
fprintf('Selected Algorithm: %s\n\n', algo1);

% Scenario 2: Busy urban intersection without signals
fprintf('Scenario 2: Busy Urban Intersection (No Signals)\n');
envType = 'urban_intersection';
density = 'high';
uncertainty = 'high';
structuredness = 0.4;  // Medium-low due to informal behavior
[algo2, params2] = selectPlanningStrategy(envType, density, uncertainty, structuredness);
fprintf('Environment: %s, Density: %s, Uncertainty: %s, Structuredness: %.2f\n', envType, density, uncertainty, structuredness);
fprintf('Selected Algorithm: %s\n\n', algo2);

% Scenario 3: Highway merge with slow-moving vehicles
fprintf('Scenario 3: Highway Merge with Slow Vehicles\n');
envType = 'highway';
density = 'medium';
uncertainty = 'low';
structuredness = 0.8;  // High due to lane markings
[algo3, params3] = selectPlanningStrategy(envType, density, uncertainty, structuredness);
fprintf('Environment: %s, Density: %s, Uncertainty: %s, Structuredness: %.2f\n', envType, density, uncertainty, structuredness);
fprintf('Selected Algorithm: %s\n\n', algo3);

% Scenario 4: Dense market area with mixed traffic
fprintf('Scenario 4: Dense Market Area\n');
envType = 'market';
density = 'very_high';
uncertainty = 'very_high';
structuredness = 0.2;  // Very low due to extreme lack of structure
[algo4, params4] = selectPlanningStrategy(envType, density, uncertainty, structuredness);
fprintf('Environment: %s, Density: %s, Uncertainty: %s, Structuredness: %.2f\n', envType, density, uncertainty, structuredness);
fprintf('Selected Algorithm: %s\n\n', algo4);

% Scenario 5: Sudden cattle-crossing event
fprintf('Scenario 5: Sudden Cattle-Crossing Event\n');
envType = 'sudden_obstacle';
density = 'medium';  // Base density
uncertainty = 'very_high';  // Due to unpredictable animal
structuredness = 0.5;  // Base structuredness
[algo5, params5] = selectPlanningStrategy(envType, density, uncertainty, structuredness);
fprintf('Environment: %s, Density: %s, Uncertainty: %s, Structuredness: %.2f\n', envType, density, uncertainty, structuredness);
fprintf('Selected Algorithm: %s\n\n', algo5);

%% Run Selected Algorithms on Sample Problems
% For demonstration, we'll run a couple of the algorithms on a sample problem

% Create a simple test environment
testMap = createTestOccupancyMap();
testObstacles = createTestObstacleList();

% Test Hybrid A* (for structured scenario)
fprintf('Testing Hybrid A* on structured environment...\n');
startState = [0 0 0];  % [x y theta]
goalState = [30 20 0]; % [x y theta]
[pathHAStar, costHAStar] = hybridAStarPlanner(startState, goalState, testMap, struct());
if ~isempty(pathHAStar)
    fprintf('Hybrid A* found path with cost: %.2f\n', costHAStar);
else
    fprintf('Hybrid A* failed to find a path.\n');
end

% Test RRT* (for unstructured scenario)
fprintf('Testing RRT* on unstructured environment...\n');
[startStateRRT, goalStateRRT] = deal([0 0 0], [25 25 0]);  % Different start/goal for variety
[pathRRTStar, costRRTStar] = rrtStarPlanner(startStateRRT, goalStateRRT, testObstacles, struct(), 1000);
if ~isempty(pathRRTStar)
    fprintf('RRT* found path with cost: %.2f\n', costRRTStar);
else
    fprintf('RRT* failed to find a path.\n');
end

%% Visualization of Results
% Visualize the planned paths for comparison

figure;
hold on;

% Show test environment
imshow(testMap, []);

% Show obstacles if available
if ~isempty(testObstacles)
    for i = 1:size(testObstacles,1)
        % Assuming circular obstacles for visualization
        % center = testObstacles(i,1:2);
        % radius = testObstacles(i,3);
        % viscircles(center, radius);
    end
end

% Show Hybrid A* path
if ~isempty(pathHAStar)
    pathPts = zeros(size(pathHAStar,1),2);
    for i = 1:size(pathHAStar,1)
        [pathPts(i,1), pathPts(i,2)] = worldToImage(pathHAStar(i,1:2), testMap);
    end
    plot(pathPts(:,1), pathPts(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Hybrid A*');
end

% Show RRT* path
if ~isempty(pathRRTStar)
    pathPts = zeros(size(pathRRTStar,1),2);
    for i = 1:size(pathRRTStar,1)
        [pathPts(i,1), pathPts(i,2)] = worldToImage(pathRRTStar(i,1:2), testMap);
    end
    plot(pathPts(:,1), pathPts(:,2), 'r-', 'LineWidth', 2, 'DisplayName', 'RRT*');
end

% Show start and goal
startImg = worldToImage(startState(1:2), testMap);
goalImg = worldToImage(goalState(1:2), testMap);
plot(startImg(1), startImg(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(goalImg(1), goalImg(2), 'rx', 'MarkerSize', 10, 'MarkerWidth', 2);

legend('show');
title('Path Planning Algorithm Comparison');
hold off;

%% Save Results
% Save the planned paths and algorithm selections for use by the system
adaptivePlanningResults = struct(
    'selectedAlgorithms', struct(
        'village_road', algo1,
        'urban_intersection', algo2,
        'highway_merge', algo3,
        'market_area', algo4,
        'cattle_crossing', algo5
    ),
    'testPaths', struct(
        'hybridAStar', pathHAStar,
        'rrtStar', pathRRTStar
    ),
    'testCosts', struct(
        'hybridAStar', costHAStar,
        'rrtStar', costRRTStar
    ),
    'timestamp', datetime('now')
);

save(fullfile(pwd, 'models', 'planning', 'adaptivePlanningResults.mat'), 'adaptivePlanningResults');
fprintf('Adaptive path planning algorithms implementation complete. Results saved to models/planning/adaptivePlanningResults.mat\n');

%% Helper Functions
function mapImg = createTestOccupancyMap()
    % Create a simple test occupancy map
    mapImg = zeros(100, 100);
    % Add some obstacles
    mapImg(30:40, 20:25) = 1;  % Rectangle obstacle
    mapImg(60:70, 50:60) = 1;  % Another rectangle obstacle
    % Add some scattered points
    mapImg(20, 30) = 1;
    mapImg(80, 80) = 1;
    mapImg(40, 70) = 1;
end

function obstacles = createTestObstacleList()
    % Create a simple test obstacle list (circles: [x y radius])
    obstacles = [
        15 15 2;
        35 30 3;
        50 20 2;
        70 70 4;
        25 60 2;
    ];
end

function [xGrid, yGrid] = worldToGrid(worldPos, resolution, mapSize)
    % Convert world coordinates to grid coordinates
    xGrid = floor(worldPos(1) / resolution) + 1;
    yGrid = floor(worldPos(2) / resolution) + 1;
    % Clamp to map boundaries
    xGrid = max(1, min(mapSize(2), xGrid));
    yGrid = max(1, min(mapSize(1), yGrid));
end

function [xWorld, yWorld] = gridToWorld(gridPos, resolution, mapSize)
    % Convert grid coordinates to world coordinates
    xWorld = (gridPos(1) - 1) * resolution;
    yWorld = (gridPos(2) - 1) * resolution;
end

function [path, cost] = astarGrid(start, goal, occupancyMap)
    % Simplified A* on grid
    % This is a placeholder implementation
    path = [];
    cost = 0;
    % In a real implementation, this would be a full A* algorithm
    % For demonstration, we'll return a simple straight line if possible
    if occupancyMap(round(goal(2)), round(goal(1))) == 0  % Goal is free
        % Simple linear path (ignoring obstacles)
        path = [linspace(start(1), goal(1), 10)'; linspace(start(2), goal(2), 10)'];
        cost = norm([goal(1)-start(1); goal(2)-start(2)]);
    end
end

function [path, cost] = astarLattice(start, goal, occupancyMap, motions, motionCosts)
    % Simplified A* on lattice with motion primitives
    % Placeholder implementation
    path = [];
    cost = 0;
    % Similar to astarGrid but using motion primitives
    if occupancyMap(round(goal(2)), round(goal(1))) == 0
        path = [linspace(start(1), goal(1), 10)'; linspace(start(2), goal(2), 10)'];
        cost = norm([goal(1)-start(1); goal(2)-start(2)]);
    end
end

function randState = sampleFreeState()
    % Sample a random free state
    randState = [rand*100 rand*100 rand*2*pi-pi];  % [x y theta]
end

function [minDist, idx] = findNearestNeighbor(nodes, point)
    % Find nearest neighbor in a list of nodes to a point
    if isempty(nodes)
        minDist = inf;
        idx = 0;
        return;
    end
    points = [nodes{:}];
    dists = sum((points(:,1:2) - point(1:2)).^2, 2);
    [minDist, idx] = min(dists);
end

function newState = steer(fromState, toState, vehicleParams)
    % Steer from one state toward another
    % Simple implementation: move a fixed distance toward target
    stepSize = 1.0;  // meters
    currentPos = fromState(1:2);
    targetPos = toState(1:2);
    direction = targetPos - currentPos;
    dist = norm(direction);

    if dist < stepSize
        newPos = targetPos;
        newTheta = toState(3);
    else
        unitDir = direction / dist;
        newPos = currentPos + unitDir * stepSize;
        % Interpolate orientation
        newTheta = fromState(3) + stepSize * 0.1;  % Simplified
    end

    newState = [newPos newTheta];
end

function isFree = isPathCollisionFree(state1, state2, obstacleList, vehicleParams)
    % Check if path between two states is collision-free
    % Simplified implementation
    isFree = true;
    % In a real implementation, this would check collision along the path
    % For demonstration, we'll do a simple check
    if ~isempty(obstacleList)
        % Check midpoint
        midPoint = (state1(1:2) + state2(1:2)) / 2;
        for i = 1:size(obstacleList,1)
            obsPos = obstacleList(i,1:2);
            if norm(midPoint - obsPos) < obstacleList(i,3)  // Assuming circular obstacles
                isFree = false;
                break;
            end
        end
    end
end

function cost = calculateMotionCost(state1, state2, vehicleParams)
    % Calculate cost of moving from state1 to state2
    % Simple distance-based cost
    cost = norm(state2(1:2) - state1(1:2));
end

function [nodes, parent, cost] = rewireTree(tree, newIdx, vehicleParams, obstacleList)
    % Rewire the RRT* tree to improve paths
    % Placeholder implementation - returns tree unchanged
    nodes = tree.Nodes;
    parent = tree.Parent;
    cost = tree.Cost;
end

function [path, totalCost] = extractPathFromTree(tree, goalIdx)
    % Extract path from RRT* tree
    if goalIdx == 0
        path = [];
        totalCost = inf;
        return;
    end

    % Backtrack from goal to root
    pathNodes = {};
    currentIdx = goalIdx;
    totalCost = 0;

    while currentIdx ~= 0
        pathNodes{end+1} = tree.Nodes{currentIdx};
        if currentIdx ~= 1  % Not the root
            parentIdx = tree.Parent{currentIdx};
            % Calculate edge cost
            edgeCost = calculateMotionCost(tree.Nodes{parentIdx}, tree.Nodes{currentIdx}, struct());
            totalCost = totalCost + edgeCost;
        end
        currentIdx = tree.Parent{currentIdx};
    end

    % Reverse to get path from start to goal
    path = fliplr([pathNodes{:}]);
    path = path';  % Transpose to get correct shape
end

function angleDiff(angle1, angle2)
    % Calculate the smallest difference between two angles
    diff = mod(angle1 - angle2 + pi, 2*pi) - pi;
    return diff;
end

function testMap = createTestOccupancyMap()
    % Create test occupancy map for planning
    testMap = zeros(50, 50);
    % Add some obstacles
    testMap(10:15, 20:25) = 1;
    testMap(30:35, 10:15) = 1;
    testMap(20:25, 35:40) = 1;
end

function testObstacles = createTestObstacleList()
    % Create test obstacle list
    testObstacles = [
        12 22 3;
        32 12 3;
        22 37 3;
        40 40 2;
        10 40 2;
    ];
end

function [worldX, worldY] = worldToImage(worldPos, mapImg)
    % Convert world coordinates to image coordinates for display
    % Assuming world origin at bottom-left, image origin at top-left
    worldX = worldPos(1);
    worldY = worldPos(2);
    imgY = size(mapImg,1) - worldY;  // Flip Y axis
    imageX = worldX + 1;  // Shift to 1-based indexing
    imageY = imgY + 1;
    worldX = imageX;
    worldY = imageY;
end

function placeholderPreds = createPlaceholderPredictions()
    % Create placeholder prediction data
    placeholderPreds = struct();
    placeholderPreds.obj1 = struct(
        'Class', 'car',
        'Positions', [10 0; 11 0; 12 0; 13 0; 14 0],
        'Velocities', [1 0; 1 0; 1 0; 1 0; 1 0],
        'Timestamps', [0 0.1 0.2 0.3 0.4]'
    );
end

function placeholderBounds = createPlaceholderBoundaries()
    % Create placeholder boundary data
    placeholderBounds = struct();
    placeholderBounds.leftBoundary = [0 -10 0; 0 10 0];  % Simple vertical line
    placeholderBounds.rightBoundary = [20 -10 20; 20 10 20];  % Simple vertical line
end