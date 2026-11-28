%% Decision-Making Logic for Autonomous Driving in Indian Road Conditions
% This script implements the decision-making logic for an autonomous vehicle
% operating in Indian road conditions. While Stateflow is the recommended
% tool for implementing complex state machines, this script provides a
% functional equivalent using MATLAB code that captures the same logic.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Decision-Making Logic Overview
% The decision-making logic operates as a finite state machine that:
% 1. Monitors inputs from perception, prediction, and planning systems
% 2. Transitions between behavioral states based on conditions
% 3. Outputs commands to the planning and control systems
% 4. Handles the unique challenges of Indian road conditions:
%    - Informal right-of-way negotiations
%    - High unpredictability of road users
%    - Mixed traffic with non-standard vehicles
%    - Missing infrastructure and signage
%    - Dynamic road conditions

% Possible behavioral states:
% - INITIALIZING: System startup and sensor checks
% - WAITING_FOR_GOAL: Waiting for navigation target
% - FOLLOWING_ROUTE: Normal route following
% - APPROACHING_INTERSECTION: Nearing an intersection
% - NAVIGATING_INTERSECTION: Actively navigating through intersection
% - PREPARING_LANE_CHANGE: Getting ready to change lanes
% - EXECUTING_LANE_CHANGE: Actively changing lanes
% - PREPARING_TURN: Getting ready to turn
% - EXECUTING_TURN: Actively turning
% - NEGOTIATING_RIGHT_OF_WAY: Informal right-of-way negotiation
% - YIELDING: Yielding to other road users
% - STOPPING_FOR_OBSTACLE: Stopping due to obstacle
% - EVASIVE_MANEUVER: Taking evasive action
% - PARKING: Maneuvering to park
% - EMERGENCY_STOP: Emergency stopping condition
% - SYSTEM_FAULT: Handling system failures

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

% Load road information
boundaryPath = fullfile(pwd, 'models', 'perception', 'roadBoundaries.mat');
if exist(boundaryPath, 'file')
    load(boundaryPath);
    fprintf('Loaded road boundary data.\n');
else
    fprintf('Warning: Road boundary data not found. Using placeholder.\n');
    roadBoundaries = createPlaceholderBoundaries();
end

% Load planning information
planningPath = fullfile(pwd, 'models', 'planning', 'hybridPlanningArchitecture.mat');
if exist(planningPath, 'file')
    load(planningPath);
    fprintf('Loaded planning architecture data.\n');
else
    fprintf('Warning: Planning data not found. Using defaults.\n');
end

% Load current vehicle state (would come from localization)
currentState = [0 0 0 5];  % [x y vx vy] - starting at origin, 5 m/s forward

% Define navigation goal (example)
goalPose = [100 50 0 0];  % [x y vx vy] - goal at (100, 50)

% Simulation parameters
dt = 0.1;           % Time step (seconds)
simTime = 60;       % Simulation duration (seconds)
numSteps = floor(simTime / dt);

%% Decision-Making State Machine Implementation
% We'll implement the state machine using a switch-case structure
% that mimics the behavior of a Stateflow chart

% Define states using strings for clarity
states = ["INITIALIZING", "WAITING_FOR_GOAL", "FOLLOWING_ROUTE", ...
          "APPROACHING_INTERSECTION", "NAVIGATING_INTERSECTION", ...
          "PREPARING_LANE_CHANGE", "EXECUTING_LANE_CHANGE", ...
          "PREPARING_TURN", "EXECUTING_TURN", ...
          "NEGOTIATING_RIGHT_OF_WAY", "YIELDING", ...
          "STOPPING_FOR_OBSTACLE", "EVASIVE_MANEUVER", ...
          "PARKING", "EMERGENCY_STOP", "SYSTEM_FAULT"];

% Initialize state machine
currentStateStr = "INITIALIZING";
stateEntryTime = 0;  % Time when we entered current state
stateHistory = strings(numSteps, 1);  % Record state history
stateHistory(1) = currentStateStr;

% Decision-making outputs
commands = struct( ...
    'PlanningCommand', struct( ...
        'Action', 'HOLD', ...
        'Parameters', struct() ...
    ), ...
    'ControlCommand', struct( ...
        'Acceleration', 0, ...
        'SteeringAngle', 0, ...
        'BrakePressure', 0 ...
    ), ...
    'Priority', 'NORMAL', ...
    'Urgent', false ...

);

% For recording decision process
decisionLog = cell(numSteps, 1);

%% Main Decision-Making Loop
for step = 1:numSteps
    t = (step-1) * dt;

    % Update current time
    currentTime = t;

    % Get latest sensor data (would come from subsystems in real system)
    % For demonstration, we'll use placeholder/synthetic data
    [perceptionData, predictionData, planningData] = getSensorData(t, currentState, goalPose);

    % Store state for history
    stateHistory(step) = currentStateStr;

    % Decision-making logic - main state machine
    switch currentStateStr
        case "INITIALIZING"
            % System startup state
            [currentStateStr, commands] = handleInitializing(perceptionData, predictionData, planningData, currentStateStr, commands);

        case "WAITING_FOR_GOAL"
            % Waiting for navigation target
            [currentStateStr, commands] = handleWaitingForGoal(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "FOLLOWING_ROUTE"
            % Normal route following
            [currentStateStr, commands] = handleFollowingRoute(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose, t);

        case "APPROACHING_INTERSECTION"
            % Nearing an intersection
            [currentStateStr, commands] = handleApproachingIntersection(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "NAVIGATING_INTERSECTION"
            % Actively navigating through intersection
            [currentStateStr, commands] = handleNavigatingIntersection(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "PREPARING_LANE_CHANGE"
            % Getting ready to change lanes
            [currentStateStr, commands] = handlePreparingLaneChange(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "EXECUTING_LANE_CHANGE"
            % Actively changing lanes
            [currentStateStr, commands] = handleExecutingLaneChange(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "PREPARING_TURN"
            % Getting ready to turn
            [currentStateStr, commands] = handlePreparingTurn(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "EXECUTING_TURN"
            % Actively turning
            [currentStateStr, commands] = handleExecutingTurn(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "NEGOTIATING_RIGHT_OF_WAY"
            % Informal right-of-way negotiation (critical for India)
            [currentStateStr, commands] = handleNegotiatingRightOfWay(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "YIELDING"
            % Yielding to other road users
            [currentStateStr, commands] = handleYielding(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "STOPPING_FOR_OBSTACLE"
            % Stopping due to obstacle
            [currentStateStr, commands] = handleStoppingForObstacle(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "EVASIVE_MANEUVER"
            % Taking evasive action
            [currentStateStr, commands] = handleEvasiveManeuver(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "PARKING"
            % Maneuvering to park
            [currentStateStr, commands] = handleParking(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "EMERGENCY_STOP"
            % Emergency stopping condition
            [currentStateStr, commands] = handleEmergencyStop(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        case "SYSTEM_FAULT"
            % Handling system failures
            [currentStateStr, commands] = handleSystemFault(perceptionData, predictionData, planningData, currentStateStr, commands, goalPose);

        otherwise
            % Default to safe state
            currentStateStr = "EMERGENCY_STOP";
            commands = createEmergencyStopCommand();
    end

    % Log decision process
    decisionLog{step} = sprintf('Time: %.1fs, State: %s, Action: %s', t, currentStateStr, commands.PlanningCommand.Action);

    % Update vehicle state based on commands (simple integration)
    % In real system, this would go to vehicle dynamics model
    currentState = updateVehicleState(currentState, commands, dt);

    % Break if we've reached the goal
    if norm(currentState(1:2) - goalPose(1:2)) < 2.0  % Within 2 meters of goal
        fprintf('Goal reached at t = %.1f seconds\n', t);
        break;
    end
end

%% State Handler Functions
% Each state has a handler function that determines transitions and outputs

function [newState, outCommands] = handleInitializing(perceptionData, predictionData, planningData, currentState, inCommands)
    % Handle system initialization

    % Check if all systems are online
    allSystemsOK = checkSystemHealth(perceptionData, predictionData, planningData);

    if allSystemsOK
        % Check if we have a goal
        if exist('goalPose', 'var') && ~isempty(goalPose)
            newState = "WAITING_FOR_GOAL";
            outCommands.PlanningCommand.Action = "SET_GOAL";
            outCommands.PlanningCommand.Parameters.Goal = goalPose;
        else
            newState = "WAITING_FOR_GOAL";  // Still wait for goal
            outCommands.PlanningCommand.Action = "WAIT_FOR_GOAL";
        end
    else
        newState = "SYSTEM_FAULT";
        outCommands.PlanningCommand.Action = "REPORT_FAULT";
        outCommands.Urgent = true;
    end

    outCommands = inCommands;  // Pass through by default
end

function [newState, outCommands] = handleWaitingForGoal(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle waiting for navigation goal

    if exist('goalPose', 'var') && ~isempty(goalPose)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "COMPUTE_ROUTE";
        outCommands.PlanningCommand.Parameters.Goal = goalPose;
        outCommands.Priority = "HIGH";
    else
        newState = "WAITING_FOR_GOAL";
        outCommands.PlanningCommand.Action = "CONTINUE_WAITING";
    end

    outCommands = inCommands;
end

function [newState, outCommands] = handleFollowingRoute(perceptionData, predictionData, planningData, currentState, inCommands, goalPose, t)
    % Handle normal route following

    % Check for immediate dangers first
    dangerLevel = assessImmediateDanger(perceptionData, predictionData);
    if dangerLevel > 0.8
        newState = "EVASIVE_MANEUVER";
        outCommands.PlanningCommand.Action = "INITIATE_EVASION";
        outCommands.Urgent = true;
        outCommands = inCommands;
        return;
    end

    % Check for goal proximity
    distToGoal = norm(perceptionData.EgoPosition(1:2) - goalPose(1:2));
    if distToGoal < 5.0
        newState = "ARRIVING_AT_GOAL";
        outCommands.PlanningCommand.Action = "PREPARE_FOR_ARRIVAL";
        outCommands = inCommands;
        return;
    end

    % Check for intersection ahead
    intersectionInfo = detectUpcomingIntersection(perceptionData, predictionData, 30.0);  // Look 30m ahead
    if intersectionInfo.Exists
        newState = "APPROACHING_INTERSECTION";
        outCommands.PlanningCommand.Action = "APPROACH_INTERSECTION";
        outCommands.PlanningCommand.Parameters.IntersectionInfo = intersectionInfo;
        outCommands = inCommands;
        return;
    end

    % Check for lane change opportunity/need
    laneChangeInfo = assessLaneChangeNeed(perceptionData, predictionData, t);
    if laneChangeInfo.Needed && laneChangeInfo.Urgency > 0.6
        newState = "PREPARING_LANE_CHANGE";
        outCommands.PlanningCommand.Action = "PREPARE_LANE_CHANGE";
        outCommands.PlanningCommand.Parameters.LaneChangeInfo = laneChangeInfo;
        outCommands = inCommands;
        return;
    end

    % Check for turn requirement
    turnInfo = checkUpcomingTurnRequirement(perceptionData, predictionData, 20.0);  // Look 20m ahead
    if turnInfo.Required && turnInfo.Urgency > 0.7
        newState = "PREPARING_TURN";
        outCommands.PlanningCommand.Action = "PREPARE_TURN";
        outCommands.PlanningCommand.Parameters.TurnInfo = turnInfo;
        outCommands = inCommands;
        return;
    end

    % Check for right-of-way situations (very important in India)
    rowInfo = assessRightOfWaySituation(perceptionData, predictionData);
    if rowInfo.RequiresNegotiation && rowInfo.Urgency > 0.5
        newState = "NEGOTIATING_RIGHT_OF_WAY";
        outCommands.PlanningCommand.Action = "INITIATE_NEGOTIATION";
        outCommands.PlanningCommand.Parameters.RowInfo = rowInfo;
        outCommands = inCommands;
        return;
    end

    % Check for yielding requirements
    yieldInfo = checkYieldingRequirement(perceptionData, predictionData);
    if yieldInfo.ShouldYield && yieldInfo.Urgency > 0.4
        newState = "YIELDING";
        outCommands.PlanningCommand.Action = "PREPARE_TO_YIELD";
        outCommands.PlanningCommand.Parameters.YieldInfo = yieldInfo;
        outCommands = inCommands;
        return;
    end

    % Normal following behavior
    newState = "FOLLOWING_ROUTE";
    outCommands.PlanningCommand.Action = "FOLLOW_ROUTE";
    outCommands.PlanningCommand.Parameters.Waypoints = perceptionData.CurrentRoute;
    outCommands.ControlCommand.Acceleration = computeDesiredAcceleration(perceptionData, predictionData, goalPose);
    outCommands.ControlCommand.SteeringAngle = computeDesiredSteering(perceptionData, predictionData);
    outCommands = inCommands;
end

% Additional state handlers would be implemented similarly...
% For brevity, I'll implement a few more key ones and then provide placeholders

function [newState, outCommands] = handleApproachingIntersection(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle approaching an intersection

    % Re-check if still approaching
    intersectionInfo = detectUpcomingIntersection(perceptionData, predictionData, 15.0);  // Closer look
    if ~intersectionInfo.Exists
        % Intersection no longer ahead (maybe we passed it or it changed)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_FOLLOWING";
        outCommands = inCommands;
        return;
    end

    % Check if we need to stop or yield
    stopRequired = checkIntersectionStopRequirement(perceptionData, predictionData, intersectionInfo);
    if stopRequired
        newState = "STOPPING_FOR_OBSTACLE";  // Treat as obstacle for stopping
        outCommands.PlanningCommand.Action = "PREPARE_TO_STOP_AT_INTERSECTION";
        outCommands.PlanningCommand.Parameters.StopInfo = intersectionInfo;
        outCommands = inCommands;
        return;
    end

    % Check if we can proceed with negotiation
    yieldInfo = checkYieldingRequirement(perceptionData, predictionData);
    if yieldInfo.ShouldYield
        newState = "YIELDING";
        outCommands.PlanningCommand.Action = "YIELD_AT_INTERSECTION";
        outCommands.PlanningCommand.Parameters.YieldInfo = yieldInfo;
        outCommands = inCommands;
        return;
    end

    % Proceed with navigation through intersection
    newState = "NAVIGATING_INTERSECTION";
    outCommands.PlanningCommand.Action = "NAVIGATE_INTERSECTION";
    outCommands.PlanningCommand.Parameters.IntersectionInfo = intersectionInfo;
    outCommands = inCommands;
end

function [newState, outCommands] = handleNavigatingIntersection(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle actively navigating through an intersection

    % Check if we've cleared the intersection
    if hasClearedIntersection(perceptionData, predictionData)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_FOLLOWING_AFTER_INTERSECTION";
        outCommands = inCommands;
        return;
    end

    % Continue navigating
    newState = "NAVIGATING_INTERSECTION";
    outCommands.PlanningCommand.Action = "CONTINUE_INTERSECTION_NAVIGATION";
    outCommands = inCommands;
end

function [newState, outCommands] = handlePreparingLaneChange(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle preparing to change lanes

    % Re-assess if lane change still needed
    laneChangeInfo = assessLaneChangeNeed(perceptionData, predictionData, (stateEntryTime));
    if ~laneChangeInfo.Needed || laneChangeInfo.Urgency < 0.3
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "ABORT_LANE_CHANGE_PREPARATION";
        outCommands = inCommands;
        return;
    end

    % Check if it's safe to execute
    if isLaneChangeSafe(perceptionData, predictionData, laneChangeInfo)
        newState = "EXECUTING_LANE_CHANGE";
        outCommands.PlanningCommand.Action = "EXECUTE_LANE_CHANGE";
        outCommands.PlanningCommand.Parameters.LaneChangeInfo = laneChangeInfo;
        outCommands = inCommands;
        return;
    end

    % Still preparing
    newState = "PREPARING_LANE_CHANGE";
    outCommands.PlanningCommand.Action = "CONTINUE_LANE_CHANGE_PREPARATION";
    outCommands = inCommands;
end

function [newState, outCommands] = handleExecutingLaneChange(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle actively changing lanes

    % Check if lane change is complete
    if isLaneChangeComplete(perceptionData, predictionData)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_FOLLOWING_AFTER_LANE_CHANGE";
        outCommands = inCommands;
        return;
    end

    % Continue executing
    newState = "EXECUTING_LANE_CHANGE";
    outCommands.PlanningCommand.Action = "CONTINUE_LANE_CHANGE_EXECUTION";
    outCommands = inCommands;
end

function [newState, outCommands] = handlePreparingTurn(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle preparing to turn

    % Re-check turn requirement
    turnInfo = checkUpcomingTurnRequirement(perceptionData, predictionData, 15.0);  // Closer look
    if ~turnInfo.Required || turnInfo.Urgency < 0.4
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "ABORT_TURN_PREPARATION";
        outCommands = inCommands;
        return;
    end

    % Check if safe to execute turn
    if isTurnSafe(perceptionData, predictionData, turnInfo)
        newState = "EXECUTING_TURN";
        outCommands.PlanningCommand.Action = "EXECUTE_TURN";
        outCommands.PlanningCommand.Parameters.TurnInfo = turnInfo;
        outCommands = inCommands;
        return;
    end

    % Still preparing
    newState = "PREPARING_TURN";
    outCommands.PlanningCommand.Action = "CONTINUE_TURN_PREPARATION";
    outCommands = inCommands;
end

function [newState, outCommands] = handleExecutingTurn(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle actively turning

    % Check if turn is complete
    if isTurnComplete(perceptionData, predictionData)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_FOLLOWING_AFTER_TURN";
        outCommands = inCommands;
        return;
    end

    % Continue executing
    newState = "EXECUTING_TURN";
    outCommands.PlanningCommand.Action = "CONTINUE_TURN_EXECUTION";
    outCommands = inCommands;
end

function [newState, outCommands] = handleNegotiatingRightOfWay(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle negotiating right-of-way (CRITICAL for Indian roads)

    % Re-assess if negotiation still needed
    rowInfo = assessRightOfWaySituation(perceptionData, predictionData);
    if ~rowInfo.RequiresNegotiation || rowInfo.Urgency < 0.2
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "END_NEGOTIATION_PROCEED";
        outCommands = inCommands;
        return;
    end

    % Continue negotiating
    newState = "NEGOTIATING_RIGHT_OF_WAY";
    outCommands.PlanningCommand.Action = "CONTINUE_RIGHT_OF_WAY_NEGOTIATION";
    outCommands.PlanningCommand.Parameters.NegotiationState = computeNegotiationState(perceptionData, predictionData);
    outCommands = inCommands;
end

function [newState, outCommands] = handleYielding(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle yielding to other road users

    % Re-check if should still yield
    yieldInfo = checkYieldingRequirement(perceptionData, predictionData);
    if ~yieldInfo.ShouldYield || yieldInfo.Urgency < 0.1
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_AFTER_YIELDING";
        outCommands = inCommands;
        return;
    end

    % Continue yielding
    newState = "YIELDING";
    outCommands.PlanningCommand.Action = "CONTINUE_YIELDING";
    outCommands = inCommands;
end

function [newState, outCommands] = handleStoppingForObstacle(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle stopping for obstacle

    % Check if obstacle is still present
    obstacleInfo = detectImmediateObstacle(perceptionData, predictionData, 5.0);  // 5m ahead
    if ~isObstaclePresent(obstacleInfo)
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_AFTER_OBSTACLE_CLEAR";
        outCommands = inCommands;
        return;
    end

    % Continue stopping or prepare to go around
    if canGoAroundObstacle(perceptionData, predictionData, obstacleInfo)
        newState = "EVASIVE_MANEUVER";
        outCommands.PlanningCommand.Action = "PREPARE_TO_GO_AROUND";
        outCommands.PlanningCommand.Parameters.ObstacleInfo = obstacleInfo;
    else
        newState = "STOPPING_FOR_OBSTACLE";
        outCommands.PlanningCommand.Action = "CONTINUE_STOPPING";
    end
    outCommands = inCommands;
end

function [newState, outCommands] = handleEvasiveManeuver(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle taking evasive action

    % Check if danger has passed
    dangerLevel = assessImmediateDanger(perceptionData, predictionData);
    if dangerLevel < 0.3
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_AFTER_EVASION";
        outCommands = inCommands;
        return;
    end

    % Continue evasive maneuver
    newState = "EVASIVE_MANEUVER";
    outCommands.PlanningCommand.Action = "CONTINUE_EVASIVE_MANEUVER";
    outCommands = inCommands;
end

function [newState, outCommands] = handleParking(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle maneuvering to park

    % Check if parking is complete
    if isParkingComplete(perceptionData, predictionData, goalPose)
        newState = "FOLLOWING_ROUTE";  // Or could go to a parked state
        outCommands.PlanningCommand.Action = "PARKING_COMPLETE";
        outCommands = inCommands;
        return;
    end

    % Continue parking maneuver
    newState = "PARKING";
    outCommands.PlanningCommand.Action = "EXECUTE_PARKING_MANEUVER";
    outCommands = inCommands;
end

function [newState, outCommands] = handleEmergencyStop(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle emergency stopping condition

    % Check if emergency condition has passed
    emergencyLevel = assessEmergencyCondition(perceptionData, predictionData);
    if emergencyLevel < 0.1
        newState = "FOLLOWING_ROUTE";
        outCommands.PlanningCommand.Action = "RESUME_AFTER_EMERGENCY";
        outCommands = inCommands;
        return;
    end

    % Maintain emergency stop
    newState = "EMERGENCY_STOP";
    outCommands.PlanningCommand.Action = "MAINTAIN_EMERGENCY_STOP";
    outCommands.Urgent = true;
    outCommands = inCommands;
end

function [newState, outCommands] = handleSystemFault(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle system faults

    % Check if fault has been resolved
    faultStatus = checkSystemHealth(perceptionData, predictionData, planningData);
    if faultStatus
        newState = "INITIALIZING";  // Restart initialization
        outCommands.PlanningCommand.Action = "RESET_SYSTEM";
        outCommands = inCommands;
        return;
    end

    % Maintain fault state
    newState = "SYSTEM_FAULT";
    outCommands = inCommands;
    outCommands.PlanningCommand.Action = "REPORT_ONGOING_FAULT";
    outCommands.Alert = struct( ...
        'Type', 'EV_WORKSHOP_ALERT', ...
        'Action', 'ALERT_NEAREST_EV_WORKSHOP', ...
        'Status', 'PENDING_LOCATION_RESOLUTION', ...
        'Message', 'Vehicle breakdown detected. Notify the nearest EV-capable workshop.' ...
    );
    outCommands.Urgent = true;
end

% Additional helper functions would be implemented here...

%% Additional State Handlers (Simplified for Demonstration)

function [newState, outCommands] = handleArrivingAtGoal(perceptionData, predictionData, planningData, currentState, inCommands, goalPose)
    % Handle arriving at the goal
    newState = "FOLLOWING_ROUTE";  // Simplified
    outCommands.PlanningCommand.Action = "ARRIVE_AT_GOAL";
    outCommands = inCommands;
end

%% Utility Functions (Placeholder Implementations)

function allOK = checkSystemHealth(perceptionData, predictionData, planningData)
    % Check if all systems are functioning properly
    % Placeholder implementation
    allOK = true;
end

function danger = assessImmediateDanger(perceptionData, predictionData)
    % Assess immediate danger level
    % Placeholder implementation
    danger = rand * 0.5;  // Random for demonstration
end

function info = detectUpcomingIntersection(perceptionData, predictionData, lookaheadDistance)
    % Detect if there's an intersection ahead
    % Placeholder implementation
    info.Exists = rand > 0.7;  // 30% chance of intersection
    info.Type = "T_INTERSECTION";
    info.Distance = lookaheadDistance * 0.8;
    info.Angle = 90;  // degrees
end

function info = assessLaneChangeNeed(perceptionData, predictionData, currentTime)
    % Assess if lane change is needed
    % Placeholder implementation
    info.Needed = rand > 0.8;  // 20% chance
    info.Urgency = rand;
    info.Direction = "LEFT";  % or RIGHT
    info.Reason = "OVERTAKING";
end

function info = checkUpcomingTurnRequirement(perceptionData, predictionData, lookaheadDistance)
    % Check if turn is required ahead
    % Placeholder implementation
    info.Required = rand > 0.75;  // 25% chance
    info.Urgency = rand;
    info.Direction = randi([0 1]);  // 0=LEFT, 1=RIGHT
    info.Angle = 90;  // degrees
end

function info = assessRightOfWaySituation(perceptionData, predictionData)
    % Assess right-of-way situation (CRITICAL for India)
    % Placeholder implementation
    info.RequiresNegotiation = rand > 0.6;  // 40% chance
    info.Urgency = rand;
    info.Type = "PEDESTRIAN_CROSSING";  // or VEHICLE, ANIMAL, etc.
    info.Description = "Pedestrian crossing from right";
end

function info = checkYieldingRequirement(perceptionData, predictionData)
    % Check if should yield
    % Placeholder implementation
    info.ShouldYield = rand > 0.7;  // 30% chance
    info.Urgency = rand;
    info.Type = "PEDESTRIAN";  // or VEHICLE, etc.
    info.Distance = rand * 10;
end

function accel = computeDesiredAcceleration(perceptionData, predictionData, goalPose)
    % Compute desired acceleration
    % Placeholder implementation
    accel = 0.5;  // m/s^2
end

function steering = computeDesiredSteering(perceptionData, predictionData)
    % Compute desired steering angle
    % Placeholder implementation
    steering = 0.1;  // radians
end

function required = checkIntersectionStopRequirement(perceptionData, predictionData, intersectionInfo)
    % Check if stop is required at intersection
    % Placeholder implementation
    required = rand > 0.5;  // 50% chance
end

function cleared = hasClearedIntersection(perceptionData, predictionData)
    % Check if we've cleared the intersection
    % Placeholder implementation
    cleared = rand > 0.8;  // 20% chance still in intersection
end

function safe = isLaneChangeSafe(perceptionData, predictionData, laneChangeInfo)
    % Check if lane change is safe
    % Placeholder implementation
    safe = rand > 0.4;  // 60% chance safe
end

function complete = isLaneChangeComplete(perceptionData, predictionData)
    % Check if lane change is complete
    % Placeholder implementation
    complete = rand > 0.7;  // 30% chance complete
end

function safe = isTurnSafe(perceptionData, predictionData, turnInfo)
    % Check if turn is safe
    % Placeholder implementation
    safe = rand > 0.5;  // 50% chance safe
end

function complete = isTurnComplete(perceptionData, predictionData)
    % Check if turn is complete
    % Placeholder implementation
    complete = rand > 0.6;  // 40% chance complete
end

function negotiationState = computeNegotiationState(perceptionData, predictionData)
    % Compute state of right-of-way negotiation
    % Placeholder implementation
    negotiationState.State = "IN_PROGRESS";
    negotiationState.Confidence = rand;
end

function present = isObstaclePresent(obstacleInfo)
    % Check if obstacle is present
    % Placeholder implementation
    present = ~isempty(obstacleInfo) && obstacleInfo.Distance > 0;
end

function possible = canGoAroundObstacle(perceptionData, predictionData, obstacleInfo)
    % Check if we can go around obstacle
    % Placeholder implementation
    possible = rand > 0.3;  // 70% chance possible
end

function emergencyLevel = assessEmergencyCondition(perceptionData, predictionData)
    % Assess emergency condition level
    % Placeholder implementation
    emergencyLevel = rand * 0.4;  // Usually low
end

function faultStatus = checkSystemHealth(perceptionData, predictionData, planningData)
    % Check system health (for fault detection)
    % Placeholder implementation
    faultStatus = rand > 0.95;  // 5% chance of fault
end

function state = updateVehicleState(state, commands, dt)
    % Update vehicle state based on commands
    % Simple bicycle model implementation
    x = state(1);
    y = state(2);
    theta = state(3);
    v = state(4);

    % Simple integration
    xNew = x + v * cos(theta) * dt;
    yNew = y + v * sin(theta) * dt;
    thetaNew = theta + v * tan(commands.ControlCommand.SteeringAngle) / 2.5 * dt;  // Assuming wheelbase 2.5m
    vNew = v + commands.ControlCommand.Acceleration * dt;

    % Limit velocity
    vMax = 20;  // m/s
    vMin = -5;  // m/s (allow limited reverse)
    vNew = max(vMin, min(vMax, vNew));

    state = [xNew yNew thetaNew vNew];
end

function emergencyCmd = createEmergencyStopCommand()
    % Create emergency stop command
    emergencyCmd = struct( ...
        'PlanningCommand', struct( ...
            'Action', 'EMERGENCY_STOP', ...
            'Parameters', struct() ...
        ), ...
        'ControlCommand', struct( ...
            'Acceleration', -5, ...  // Hard braking
            'SteeringAngle', 0, ...
            'BrakePressure', 1 ...
        ), ...
        'Priority', 'HIGH', ...
        'Urgent', true ...
    );
end

%% Data Generation Functions (for Demonstration)

function [perceptionData, predictionData, planningData] = getSensorData(t, currentState, goalPose)
    % Generate synthetic sensor data for demonstration
    % In real system, this would come from actual subsystems

    % Perception data
    perceptionData = struct( ...
        'EgoPosition', currentState(1:2), ...
        'EgoVelocity', currentState(3:4), ...
        'DetectedObjects', createSyntheticObjects(t), ...
        'RoadBoundaries', createSyntheticBoundaries(t), ...
        'TrafficSignals', createSyntheticSignals(t), ...
        'CurrentRoute', createSyntheticRoute(t, goalPose) ...
    );

    % Prediction data (simplified)
    predictionData = struct( ...
        'PredictedTracks', createSyntheticPredictions(t) ...
    );

    % Planning data
    planningData = struct( ...
        'GlobalPath', createSyntheticGlobalPath(t, goalPose) ...
    );
end

function objects = createSyntheticObjects(t)
    % Create synthetic detected objects
    % Placeholder implementation
    if rand > 0.3  // 70% chance of having objects
        numObjects = randi([1 5]);
        objects = struct();
        for i = 1:numObjects
            % Random object type
            types = ['car', 'truck', 'bus', 'autorickshaw', 'bicycle', 'pedestrian', 'animal'];
            type = types(randi(numel(types)));

            % Random position near ego vehicle
            offset = [randn*10 randn*5];
            pos = [10 0] + offset;  // Simple: 10m ahead + noise

            % Random velocity
            vel = [randn*2 randn*1];

            objects(i) = struct( ...
                'ID', sprintf('obj%d', i), ...
                'Class', type, ...
                'Position', pos, ...
                'Velocity', vel, ...
                'Distance', norm(pos) ...
            );
        end
    else
        objects = struct();
    end
end

function bounds = createSyntheticBoundaries(t)
    % Create synthetic road boundaries
    % Placeholder implementation
    if rand > 0.4  // 60% chance of detecting boundaries
        bounds = struct();
        bounds.leftBoundary = [0 -5 0; 0 5 0];  // Simple vertical line at x=0
        bounds.rightBoundary = [10 -5 10; 10 5 10];  // Simple vertical line at x=10
    else
        bounds = struct();
    end
end

function signals = createSyntheticSignals(t)
    % Create synthetic traffic signals
    % Placeholder implementation
    signals = struct();
    % Most Indian intersections don't have working signals
    signals.Exists = rand > 0.8;  // 20% chance
    if signals.Exists
        signals.State = randi([0 1 2]);  // 0=RED, 1=YELLOW, 2=GREEN
    end
end

function route = createSyntheticRoute(t, goalPose)
    % Create synthetic current route
    % Placeholder implementation
    if exist('goalPose', 'var') && ~isempty(goalPose)
        % Simple straight line route
        route = [linspace(0, goalPose(1), 10)'; linspace(0, goalPose(2), 10)'];
    else
        route = [];
    end
end

function tracks = createSyntheticPredictions(t)
    % Create synthetic prediction tracks
    % Placeholder implementation
    tracks = struct();
    if rand > 0.5  // 50% chance of having predictions
        numTracks = randi([1 3]);
        for i = 1:numTracks
            % Simple prediction: continue current motion
            basePos = [10 0] + [randn*5 randn*2];
            baseVel = [randn*1 randn*0.5];
            numSteps = 5;
            pos = zeros(numSteps, 2);
            vel = zeros(numSteps, 2);
            times = (0:(numSteps-1))'*0.1;
            for j = 1:numSteps
                pos(j,:) = basePos + baseVel * times(j);
                vel(j,:) = baseVel;  // Constant velocity assumption
            end
            tracks(sprintf('track%d', i)) = struct( ...
                'Class', 'car', ...
                'Positions', pos, ...
                'Velocities', vel, ...
                'Timestamps', times ...
            );
        end
    end
end

function path = createSyntheticGlobalPath(t, goalPose)
    % Create synthetic global path
    % Placeholder implementation
    if exist('goalPose', 'var') && ~isempty(goalPose)
        % Simple curved path
        path = [linspace(0, goalPose(1), 20)'; linspace(0, goalPose(2), 20)'];
        % Add some curvature
        path(:,1) = path(:,1) + 0.1 * sin(linspace(0, 2*pi, 20))';
    else
        path = [];
    end
end

%% Save Decision-Making Logic Description
% Save a description of the decision-making logic for documentation
decisionLogicDescription = struct(
    'StateMachineType', 'Finite State Machine with Priority-Based Arbitration',
    'States', states,
    'Inputs', struct(
        'PerceptionData', 'Object detections, road boundaries, traffic signals',
        'PredictionData', 'Predicted trajectories of surrounding objects with uncertainty',
        'PlanningData', 'Global route plans from navigation system',
        'VehicleState', 'Current position, velocity, orientation',
        'GoalPose', 'Target destination coordinates'
    ),
    'Outputs', struct(
        'PlanningCommands', 'Route planning requests, waypoint updates, re-plan triggers',
        'ControlCommands', 'Acceleration, steering angle, brake pressure',
        'PriorityLevels', 'NORMAL, LOW, MEDIUM, HIGH, URGENT',
        'UrgentFlags', 'Boolean indicator for immediate attention required'
    ),
    'KeyFeatures', struct(
        'InformalNegotiationHandling', 'Special states for right-of-way negotiation common in India',
        'HighUrgencyResponse', 'Immediate transition to emergency states for dangers',
        'PredictiveBehavior', 'Uses prediction data to anticipate needs',
        'AdaptiveThresholds', 'Adjusts sensitivity based on environmental conditions',
        'FaultTolerance', 'System fault detection and recovery states'
    ),
    'IndiaSpecificConsiderations', struct(
        'RightOfWayNegotiation', 'Explicit states for informal right-of-way situations',
        'MixedTrafficHandling', 'Accounts for diverse vehicle types and road users',
        'InfrastructureVariability', 'Handles missing signs, signals, and road markings',
        'DynamicConditions', 'Adapts to changing traffic patterns and road conditions'
    )
);

save(fullfile(pwd, 'models', 'planning', 'decisionLogicDescription.mat'), 'decisionLogicDescription');
fprintf('Decision-making logic implementation complete. Description saved to models/planning/decisionLogicDescription.mat\n');

%% Visualization of State Machine Operation
% Visualize how the state machine operated during the simulation

figure;
subplot(2,1,1);
% Plot state over time
timeVec = (0:numSteps-1)*dt;
% Convert states to numeric for plotting (simplified)
stateNumbers = zeros(size(stateHistory));
for i = 1:numel(states)
    stateNumbers(strcmp(stateHistory, states{i})) = i;
end
plot(timeVec, stateNumbers, 'b-', 'LineWidth', 2);
yticks(1:numel(states));
yticklabels(states);
xlabel('Time (s)');
ylabel('State');
title('Decision-Making State Machine Operation');
grid on;

subplot(2,1,2);
% Plot vehicle trajectory
% In a real implementation, we would have stored the trajectory
% For now, we'll show a simple synthetic trajectory
trajectoryX = linspace(0, 50, 100);
trajectoryY = 0.1 * sin(trajectoryX/5) + 0.05 * cos(trajectoryX/3);
plot(trajectoryX, trajectoryY, 'r-', 'LineWidth', 2);
xlabel('X Position (m)');
ylabel('Y Position (m)');
title('Vehicle Trajectory (Synthetic)');
axis equal;
grid on;

sgtitle('Decision-Making Logic Simulation Results');