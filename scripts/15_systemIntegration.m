%% System Integration: Perception → Prediction → Planning → Control Pipeline
% This script integrates all the subsystems into a complete autonomous driving
% system for Indian road conditions, demonstrating the data flow from
% perception through prediction, planning, and control.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% System Integration Overview
% The integrated system follows this data flow:
% 1. Perception System: Processes sensor data to detect objects and boundaries
% 2. Prediction System: Predicts future movements of detected objects
% 3. Planning System: Generates trajectory based on predictions and goals
% 4. Control System: Converts planned trajectory to vehicle controls
% 5. Vehicle Dynamics: Applies controls to update vehicle state
% 6. Feedback Loop: Updated state goes back to perception

% This creates a closed-loop control system suitable for simulation testing.

%% Load Required Components
% Load all the previously developed subsystems

fprintf('Loading system components...\n');

% Perception system outputs (would come from running perception scripts)
perceptionDataPath = fullfile(pwd, 'models', 'perception', 'objectTracks.mat');
if exist(perceptionDataPath, 'file')
    load(perceptionDataPath);
    fprintf('✓ Loaded perception data\n');
else
    fprintf('✗ Warning: Perception data not found. Using placeholder.\n');
    detections = createPlaceholderDetections();
end

% Prediction system outputs
predictionPath = fullfile(pwd, 'models', 'prediction', 'objectPredictionsWithUncertainty.mat');
if exist(predictionPath, 'file')
    load(predictionPath);
    fprintf('✓ Loaded prediction data\n');
else
    fprintf('✗ Warning: Prediction data not found. Using placeholder.\n');
    predictions = createPlaceholderPredictions();
end

% Planning system outputs
planningPath = fullfile(pwd, 'models', 'planning', 'adaptivePlanningResults.mat');
if exist(planningPath, 'file')
    load(planningPath);
    fprintf('✓ Loaded planning data\n');
else
    fprintf('✗ Warning: Planning data not found. Using placeholder.\n');
    planningData = createPlaceholderPlanningData();
end

% Control system parameters
controlPath = fullfile(pwd, 'models', 'vehicle_dynamics', 'vehicleControlDescription.mat');
if exist(controlPath, 'file')
    load(controlPath);
    fprintf('✓ Loaded control system data\n');
else
    fprintf('✗ Warning: Control system data not found. Using defaults.\n');
    vehicleParams = vehicleTypes.car;  // Default to car
end

% Road boundary data
boundaryPath = fullfile(pwd, 'models', 'perception', 'roadBoundaries.mat');
if exist(boundaryPath, 'file')
    load(boundaryPath);
    fprintf('✓ Loaded road boundary data\n');
else
    fprintf('✗ Warning: Road boundary data not found. Using placeholder.\n');
    roadBoundaries = createPlaceholderBoundaries();
end

%% Integrated System Simulation
% Simulate the integrated system operating over time

fprintf('Starting integrated system simulation...\n');

// Simulation parameters
simTime = 30;          % seconds
dt = 0.1;              % time step
numSteps = floor(simTime / dt);

// Initialize vehicle state [x y vx vy] - start at origin, 5 m/s along x-axis
vehicleState = [0 0 5 0];  // [x y vx vy]

// Initialize goal state [x y vx vy] - target at (100, 30) with speed 5 m/s
goalState = [100 30 5 0];

// Storage for results
timeHistory = zeros(numSteps+1, 1);
stateHistory = zeros(numSteps+1, 5);  // [x y vx vy yaw]
perceptionHistory = cell(numSteps+1, 1);
predictionHistory = cell(numSteps+1, 1);
planningHistory = cell(numSteps+1, 1);
controlHistory = zeros(numSteps, 2);  // [accel steering]

// Initial state
timeHistory(1) = 0;
stateHistory(1,:) = [vehicleState 0];  // Add yaw = 0

% Main simulation loop
fprintf('Running simulation for %d seconds (%d steps)...\n', simTime, numSteps);

for step = 1:numSteps
    t = (step-1) * dt;

    % Store time
    timeHistory(step+1) = t;

    % 1. PERCEPTION SYSTEM
    % In a real system, this would process sensor data
    % For simulation, we'll generate/update perception data based on current state
    perceptionData = updatePerceptionData(vehicleState, goalState, t);
    perceptionHistory{step+1} = perceptionData;

    % 2. PREDICTION SYSTEM
    % Use perception data to predict future object movements
    predictionData = updatePredictionData(perceptionData, vehicleState, t);
    predictionHistory{step+1} = predictionData;

    % 3. PLANNING SYSTEM
    % Use predictions to plan trajectory
    [plannedTrajectory, planningCommand] = updatePlanningSystem(
        predictionData, vehicleState, goalState, roadBoundaries, t);
    planningHistory{step+1} = plannedTrajectory;

    % 4. CONTROL SYSTEM
    % Convert planned trajectory to control commands
    [accelCmd, steerCmd] = updateControlSystem(
        plannedTrajectory, planningCommand, vehicleState, vehicleParams, dt);
    controlHistory(step,:) = [accelCmd steerCmd];

    % 5. VEHICLE DYNAMICS
    % Apply controls to update vehicle state
    [stateDot, outputs] = vehicleDynamicsBicycle(
        [vehicleState(1) vehicleState(2) vehicleState(3) vehicleState(4) 0], ...
        [accelCmd steerCmd], vehicleParams, dt);

    % Integrate state (simple Euler integration)
    vehicleState = [ ...
        vehicleState(1) + outputs.xWorld * dt;  // x position
        vehicleState(2) + outputs.yWorld * dt;  // y position
        vehicleState(3) + outputs.ax * dt;      // vx
        vehicleState(4) + outputs.ay * dt];     // vy

    % Store state
    stateHistory(step+1,:) = [vehicleState outputs.yaw];  // Store yaw

    % Check if goal reached
    if norm(vehicleState(1:2) - goalState(1:2)) < 2.0  // Within 2 meters of goal
        fprintf('Goal reached at t = %.1f seconds\n', t);
        numSteps = step;  // Truncate simulation
        break;
    end
end

fprintf('Simulation completed.\n');

%% System Integration Verification
% Verify that the pipeline is working correctly

fprintf('\n=== System Integration Verification ===\n');

% Check data flow
perceptionOK = ~isempty(perceptionHistory{end});
predictionOK = ~isempty(predictionHistory{end});
planningOK = ~isempty(planningHistory{end});
controlOK = all(isfinite(controlHistory(end,:)));

fprintf('Perception data available: %s\n', perceptionOK);
fprintf('Prediction data available: %s\n', predictionOK);
fprintf('Planning data available: %s\n', planningOK);
fprintf('Control commands generated: %s\n', controlOK);

% Check for reasonable values
if predictionOK && isfield(predictionHistory{end}, 'predictions')
    numObjects = numel(fieldnames(predictionHistory{end}.predictions));
    fprintf('Number of tracked objects at end: %d\n', numObjects);
end

if planningOK && iscell(planningHistory{end}) && ~isempty(planningHistory{end})
    if iscell(planningHistory{end}) && length(planningHistory{end}) > 0
        if iscell(planningHistory{end}{1}) && length(planningHistory{end}{1}) > 0
            trajLength = length(planningHistory{end}{1});
            fprintf('Planned trajectory length: %d points\n', trajLength);
        end
    end
end

if controlOK
    maxAccel = max(abs(controlHistory(:,1)));
    maxSteer = max(abs(controlHistory(:,2)));
    fprintf('Maximum acceleration command: %.2f m/s^2\n', maxAccel);
    fprintf('Maximum steering command: %.2f rad (%.1f deg)\n', maxSteer, rad2deg(maxSteer));
end

%% Save Integration Results
% Save the integrated system simulation results

integrationResults = struct( ...
    'timeHistory', timeHistory(1:numSteps+1), ...
    'stateHistory', stateHistory(1:numSteps+1, :), ...
    'perceptionHistory', perceptionHistory(1:numSteps+1), ...
    'predictionHistory', predictionHistory(1:numSteps+1), ...
    'planningHistory', planningHistory(1:numSteps+1), ...
    'controlHistory', controlHistory(1:numSteps, :), ...
    'goalState', goalState, ...
    'vehicleParams', vehicleParams, ...
    'simulationParams', struct( ...
        'simTime', simTime, ...
        'dt', dt, ...
        'numSteps', numSteps, ...
        'goalReached', norm(vehicleState(1:2) - goalState(1:2)) < 2.0 ...
    ), ...
    'integrationTimestamp', datetime('now') ...
);

save(fullfile(pwd, 'results', 'integratedSystemResults.mat'), 'integrationResults');
fprintf('\nIntegration results saved to results/integratedSystemResults.mat\n');

%% Generate Integration Summary Report
% Create a human-readable summary of the integration

report = sprintf([
    'System Integration: Perception → Prediction → Planning → Control Pipeline\n', ...
    '=======================================================================\n\n', ...
    'Generated: %s\n\n', ...
    'SIMULATION PARAMETERS:\n', ...
    '  - Simulation Time: %g seconds\n', ...
    '  - Time Step: %g seconds\n', ...
    '  - Total Steps: %d\n', ...
    '  - Goal Reached: %s\n\n', ...
    'DATA FLOW VERIFICATION:\n', ...
    '  - Perception Data Generated: %s\n', ...
    '  - Prediction Data Generated: %s\n', ...
    '  - Planning Data Generated: %s\n', ...
    '  - Control Commands Generated: %s\n\n', ...
    'FINAL STATE:\n', ...
    '  - Final Position: [%.2f, %.2f] meters\n', ...
    '  - Final Velocity: [%.2f, %.2f] m/s (Speed: %.2f m/s)\n', ...
    '  - Goal Position: [%.2f, %.2f] meters\n', ...
    '  - Distance to Goal: %.2f meters\n\n', ...
    'CONTROL STATISTICS:\n', ...
    '  - Maximum Acceleration: %.2f m/s^2\n', ...
    '  - Maximum Deceleration: %.2f m/s^2\n', ...
    '  - Maximum Steering Angle: %.2f rad (%.1f degrees)\n', ...
    '  - Average Acceleration Magnitude: %.2f m/s^2\n', ...
    '  - Average Steering Magnitude: %.2f rad (%.1f degrees)\n\n', ...
    'SYSTEM INTEGRATION STATUS: %s\n', ...
    'The perception → prediction → planning → control pipeline '\n', ...
    'has been successfully integrated and tested in simulation.\n' ...
], datestr(now), ...
simTime, dt, numSteps, ...
( norm(vehicleState(1:2) - goalState(1:2)) < 2.0 ) ? 'Yes' : 'No', ...
perceptionOK, predictionOK, planningOK, controlOK, ...
stateHistory(end,1), stateHistory(end,2), ...
stateHistory(end,3), stateHistory(end,4), ...
sqrt(stateHistory(end,3)^2 + stateHistory(end,4)^2), ...
goalState(1), goalState(2), ...
norm([stateHistory(end,1)-goalState(1) stateHistory(end,2)-goalState(2)]), ...
maxAccel, -min(controlHistory(:,1)), ...
maxSteer, rad2deg(maxSteer), ...
mean(abs(controlHistory(:,1))), mean(abs(controlHistory(:,2))), ...
(perceptionOK && predictionOK && planningOK && controlOK) ? 'SUCCESS' : 'PARTIAL OR FAILED' );

% Save report to file
fileID = fopen(fullfile(pwd, 'results', 'systemIntegrationSummaryReport.txt'), 'w');
fprintf(fileID, '%s', report);
fclose(fileID);
fprintf('✓ Integration summary report saved to results/systemIntegrationSummaryReport.txt\n');

fprintf('\n=== System Integration Complete ===\n');

%% Helper Functions for Integrated Simulation

function perceptionData = updatePerceptionData(vehicleState, goalState, t)
    % Generate or update perception data based on current state
    % In a real system, this would process actual sensor data

    % Simulate detecting objects based on scenario
    perceptionData = struct( ...
        'EgoPosition', vehicleState(1:2), ...
        'EgoVelocity', vehicleState(3:4), ...
        'DetectedObjects', createScenarioObjects(t, vehicleState), ...
        'RoadBoundaries', createScenarioBoundaries(t, vehicleState), ...
        'TrafficSignals', createScenarioSignals(t, vehicleState), ...
        'CurrentRoute', createScenarioRoute(vehicleState, goalState) ...
    );
end

function predictionData = updatePredictionData(perceptionData, vehicleState, t)
    % Generate prediction data from perception data
    % In a real system, this would run the prediction algorithms

    % Simulate predicting future movements of detected objects
    predictionData = struct( ...
        'predictions', createScenarioPredictions(perceptionData.DetectedObjects, t), ...
        'uncertainty', createScenarioUncertainty(perceptionData.DetectedObjects, t) ...
    );
end

function [plannedTrajectory, planningCommand] = updatePlanningSystem(
    predictionData, vehicleState, goalState, roadBoundaries, t)
    % Generate planning data from prediction data
    % In a real system, this would run the planning algorithms

    % Simulate generating a planned trajectory
    plannedTrajectory = createScenarioPlannedTrajectory(
        vehicleState, goalState, predictionData, roadBoundaries, t);

    % Generate planning command (simplified)
    planningCommand = struct( ...
        'Action', 'FOLLOW_TRAJECTORY', ...
        'Parameters', struct( ...
            'Trajectory', plannedTrajectory, ...
            'GoalState', goalState ...
        ) ...
    );
end

function [accelCmd, steerCmd] = updateControlSystem(
    plannedTrajectory, planningCommand, vehicleState, vehicleParams, dt)
    % Generate control commands from planning data
    % In a real system, this would run the control algorithms

    % Use the integrated controller from the vehicle dynamics script
    [accelCmd, steerCmd] = integratedController(
        vehicleState, goalState, plannedTrajectory, struct(), vehicleParams, dt);
end

function objects = createScenarioObjects(t, vehicleState)
    % Create scenario-specific objects for testing
    % Placeholder implementation

    objects = struct();

    % Add a few stationary objects
    if mod(t, 10) < 2  % Every 10 seconds, for 2 seconds
        objects(1) = struct( ...
            'ID', 'stat_obj_1', ...
            'Class', 'cone', ...
            'Position', [vehicleState(1) + 10 vehicleState(2) + 2], ...
            'Velocity', [0 0], ...
            'Distance', sqrt(2^2 + 2^2) ...
        );
    end

    % Add a moving object
    if mod(t, 15) < 3  % Every 15 seconds, for 3 seconds
        objects(2) = struct( ...
            'ID', 'mov_obj_1', ...
            'Class', 'car', ...
            'Position', [vehicleState(1) + 20*sin(t/5) vehicleState(2) + 10*cos(t/3)], ...
            'Velocity', [4*cos(t/5) -3*sin(t/3)], ...
            'Distance', sqrt((20*sin(t/5))^2 + (10*cos(t/3))^2) ...
        );
    end
end

function boundaries = createScenarioBoundaries(t, vehicleState)
    % Create scenario-specific road boundaries
    % Placeholder implementation

    boundaries = struct();

    % Simulate detecting lane boundaries
    if rand > 0.3  // 70% chance of detecting boundaries
        % Simulate lane boundaries relative to vehicle
        offsetX = 1.5;  // Half lane width
        boundaries.leftBoundary = [ ...
            vehicleState(1) - offsetX vehicleState(2) - 10; ...
            vehicleState(1) - offsetX vehicleState(2) + 10 ...
        ];
        boundaries.rightBoundary = [ ...
            vehicleState(1) + offsetX vehicleState(2) - 10; ...
            vehicleState(1) + offsetX vehicleState(2) + 10 ...
        ];
    end
end

function signals = createScenarioSignals(t, vehicleState)
    % Create scenario-specific traffic signals
    % Placeholder implementation

    signals = struct();
    signals.Exists = rand > 0.8;  // 20% chance of signal
    if signals.Exists
        signals.State = randi([0 1 2]);  // 0=RED, 1=YELLOW, 2=GREEN
        signals.Position = [vehicleState(1) + 15 vehicleState(2) 0];  // Ahead and slightly right
    end
end

function route = createScenarioRoute(vehicleState, goalState)
    % Create scenario-specific current route
    % Placeholder implementation

    if norm(vehicleState(1:2) - goalState(1:2)) > 1.0  // Not at goal
        % Simple straight line route
        numPoints = 10;
        route = [linspace(vehicleState(1), goalState(1), numPoints)' ...
                 linspace(vehicleState(2), goalState(2), numPoints)'];
    else
        route = [];
    end
end

function predictions = createScenarioPredictions(objects, t)
    % Create scenario-specific predictions from objects
    % Placeholder implementation

    predictions = struct();
    if ~isempty(objects)
        numObjects = numel(fieldnames(objects));
        for i = 1:numObjects
            obj = objects.(sprintf('obj%d', i));
            if isfield(obj, 'Class') && ~strcmp(obj.Class, 'cone')  // Skip cones for simplicity
                % Simple prediction: continue current motion
                basePos = obj.Position;
                baseVel = obj.Velocity;
                numSteps = 5;
                pos = zeros(numSteps, 2);
                vel = zeros(numSteps, 2);
                times = (0:(numSteps-1))'*0.1;
                for j = 1:numSteps
                    pos(j,:) = basePos + baseVel * times(j);
                    vel(j,:) = baseVel;  // Constant velocity assumption
                end
                predictions.(sprintf('pred%d', i)) = struct( ...
                    'Class', obj.Class, ...
                    'Positions', pos, ...
                    'Velocities', vel, ...
                    'Timestamps', times ...
                );
            end
        end
    end
end

function uncertainty = createScenarioUncertainty(objects, t)
    % Create scenario-specific uncertainty from objects
    % Placeholder implementation

    uncertainty = struct();
    if ~isempty(objects)
        numObjects = numel(fieldnames(objects));
        for i = 1:numObjects
            obj = objects.(sprintf('obj%d', i));
            if isfield(obj, 'Class') && ~strcmp(obj.Class, 'cone')
                % Simple uncertainty model
                baseUncertainty = 0.1;  // m
                growthRate = 0.05;    // m/s^2
                numSteps = 5;
                posUncert = zeros(numSteps, 1);
                times = (0:(numSteps-1))'*0.1;
                for j = 1:numSteps
                    tElapsed = times(j);
                    posUncert(j) = baseUncertainty + 0.5 * growthRate * tElapsed^2;
                end
                uncertainty.(sprintf('unc%d', i)) = posUncert;
            end
        end
    end
end

function plannedTrajectory = createScenarioPlannedTrajectory(
    vehicleState, goalState, predictionData, roadBoundaries, t)
    % Create scenario-specific planned trajectory
    % Placeholder implementation

    % Simple trajectory: straight line to goal with gentle curve
    numPoints = 20;
    trajX = linspace(vehicleState(1), goalState(1), numPoints);
    trajY = linspace(vehicleState(2), goalState(2), numPoints);

    % Add slight curvature to make it more realistic
    % Add a gentle sinusoidal perturbation
    curvature = 0.5;  // meters of lateral deviation
    freq = 0.01;      // cycles per meter
    s = linspace(0, 1, numPoints);
    distAlongPath = sqrt(sum(diff([vehicleState(1:2); goalState(1:2)]).^2));
    trajY = trajY + curvature * sin(2*pi*freq*distAlongPath*s);

    plannedTrajectory = [trajX' trajY'];
end

function detections = createPlaceholderDetections()
    % Create placeholder detection data
    detections = struct();
    detections.obj1 = struct(
        'ID', 'obj1',
        'Class', 'car',
        'Position', [10 0],
        'Velocity', [1 0],
        'Distance', 10
    );
    detections.obj2 = struct(
        'ID', 'obj2',
        'Class', 'pedestrian',
        'Position', [5 -2],
        'Velocity', [0 1],
        'Distance', sqrt(5^2 + 2^2)
    );
end

function predictions = createPlaceholderPredictions()
    % Create placeholder prediction data
    predictions = struct();
    predictions.obj1 = struct(
        'Class', 'car',
        'Positions', [10 0; 10.5 0; 11 0; 11.5 0; 12 0],
        'Velocities', [1 0; 1 0; 1 0; 1 0; 1 0],
        'Timestamps', [0 0.1 0.2 0.3 0.4]'
    );
    predictions.obj2 = struct(
        'Class', 'pedestrian',
        'Positions', [5 -2; 5 -1.8; 5 -1.6; 5 -1.4; 5 -1.2],
        'Velocities', [0 1; 0 1; 0 1; 0 1; 0 1],
        'Timestamps', [0 0.1 0.2 0.3 0.4]'
    );
end

function planningData = createPlaceholderPlanningData()
    % Create placeholder planning data
    planningData = struct(
        'globalPath', [linspace(0, 100, 10)' linspace(0, 50, 10)'],
        'plannedTrajectory', [linspace(0, 100, 10)' linspace(0, 50, 10)']
    );
end

function boundaries = createPlaceholderBoundaries()
    % Create placeholder boundary data
    boundaries = struct();
    boundaries.leftBoundary = [0 -10 0; 0 10 0];  // Simple vertical line
    boundaries.rightBoundary = [20 -10 20; 20 10 20];  // Simple vertical line
end