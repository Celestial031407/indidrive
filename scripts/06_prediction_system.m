%% Prediction System for Diverse Agent Motions in Indian Road Conditions
% This script implements motion prediction models for various road users
% commonly found in Indian traffic, including vehicles, pedestrians,
% autorickshaws, bicycles, pushcarts, and animals.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Prediction System Overview
% The prediction system uses different models for different agent types:
% 1. Vehicles (cars, trucks, buses): Intelligent Driver Model (IDM) + Lane Change Model
% 2. Pedestrians: Social Force Model + Destination-Based Model
% 3. Autorickshaws: Maneuver-Based Model (high lane-changing propensity)
% 4. Bicycles/Cyclists: Hybrid Vehicle-Pedestrian Model
% 5. Pushcarts: Slow-Moving Object Model
% 6. Animals: Random Walk + Attraction/Avoidance Model
% 7. Unknown/Fallback: Gaussian Process Regression

%% Load Detection Results (from perception system)
% In a real system, this would come from the perception system's object detection and tracking
detectionResultsPath = fullfile(pwd, 'models', 'perception', 'objectTracks.mat');
if exist(detectionResultsPath, 'file')
    load(detectionResultsPath);
    fprintf('Loaded detection results from perception system.\n');
else
    % Create synthetic detection results for demonstration
    detections = createSyntheticDetections();
    fprintf('Using synthetic detection results for demonstration.\n');
end

% Format: detections is a structure array with fields:
% - ID: unique identifier
% - Class: object class (car, pedestrian, autorickshaw, etc.)
% - Position: [x y] in world coordinates (meters)
% - Velocity: [vx vy] in world coordinates (m/s)
% - Dimensions: [length width height] (meters)
% - Timestamp: time of detection

%% Time Step and Prediction Horizon
dt = 0.1;                    % Time step (seconds)
predictionHorizon = 5.0;     % How far to predict ahead (seconds)
numPredictionSteps = floor(predictionHorizon / dt);

%% Initialize Prediction Models for Different Agent Types
% Each agent type gets a specialized prediction model

% Parameters for different vehicle types (from literature and observation)
vehicleParams = struct(
    'car', struct(
        'v0', 30,              % Desired speed (m/s)
        'T', 1.5,              % Safe time headway (s)
        'a', 1.5,              % Maximum acceleration (m/s^2)
        'b', 2.0,              % Comfortable deceleration (m/s^2)
        's0', 2,               % Minimum gap (m)
        'laneChangeProb', 0.02 % Probability of lane change per second
    ),
    'truck', struct(
        'v0', 25,
        'T', 2.0,
        'a', 1.0,
        'b', 1.5,
        's0', 3,
        'laneChangeProb', 0.005
    ),
    'bus', struct(
        'v0', 22,
        'T', 2.5,
        'a', 1.2,
        'b', 1.8,
        's0', 3,
        'laneChangeProb', 0.008
    ),
    'autorickshaw', struct(
        'v0', 18,
        'T', 1.0,
        'a', 2.0,
        'b', 2.5,
        's0', 1,
        'laneChangeProb', 0.15  % High lane changing tendency
    )
);

% Pedestrian parameters
pedestrianParams = struct(
    'v0', 1.4,                % Desired walking speed (m/s)
    'sigma', 0.3,             % Noise parameter
    'lambda', 0.5,            % Coupling strength
    'tau', 0.5                % Time delay for reaction
);

% Animal parameters (simplified)
animalParams = struct(
    'v0', 2.0,                % Varied speed
    'turnProb', 0.1,          % Probability of changing direction per step
    'attractionStrength', 0.2 % Tendency to move toward/away from stimuli
);

%% Prediction Function Dispatcher
% Select appropriate prediction model based on object class
predictionFuns = containers.Map;
predictionFuns('car') = @(state, dt) predictVehicleIDM(state, dt, vehicleParams.car);
predictionFuns('truck') = @(state, dt) predictVehicleIDM(state, dt, vehicleParams.truck);
predictionFuns('bus') = @(state, dt) predictVehicleIDM(state, dt, vehicleParams.bus);
predictionFuns('autorickshaw') = @(state, dt) predictAutorickshawManeuver(state, dt, vehicleParams.autorickshaw);
predictionFuns('pedestrian') = @(state, dt) predictPedestrianSocialForce(state, dt, pedestrianParams);
predictionFuns('bicycle') = @(state, dt) predictCyclistHybrid(state, dt);
predictionFuns('pushcart') = @(state, dt) predictSlowMovingObject(state, dt);
predictionFuns('animal') = @(state, dt) predictAnimalRandomWalk(state, dt, animalParams);
predictionFuns('rider') = @(state, dt) predictCyclistHybrid(state, dt);  % Treat rider as cyclist
predictionFuns('vehicle fallback') = @(state, dt) predictVehicleIDM(state, dt, vehicleParams.car);  % Default to car

%% Prediction Storage
% Store predictions for each object at each future time step
predictions = struct();  % Will be populated with predicted trajectories

%% Main Prediction Loop
% Predict future states for each detected object
for i = 1:numel(detections)
    obj = detections(i);

    % Initialize trajectory storage for this object
    objID = obj.ID;
    predictions.(char(objID)) = struct( ...
        'Class', obj.Class, ...
        'Timestamps', zeros(numPredictionSteps+1, 1), ...
        'Positions', zeros(numPredictionSteps+1, 2), ...
        'Velocities', zeros(numPredictionSteps+1, 2), ...
        'Uncertainty', zeros(numPredictionSteps+1, 1)  % Will be filled by uncertainty module
    );

    % Set initial condition (current state)
    predictions.(char(objID)).Timestamps(1) = obj.Timestamp;
    predictions.(char(objID)).Positions(1, :) = obj.Position;
    predictions.(char(objID)).Velocities(1, :) = obj.Velocity;

    % Predict future states
    currentState = [obj.Position(1), obj.Position(2), obj.Velocity(1), obj.Velocity(2)];

    for step = 2:numPredictionSteps+1
        % Time for this prediction step
        predictions.(char(objID)).Timestamps(step) = obj.Timestamp + (step-1)*dt;

        % Select appropriate prediction model based on class
        if predictionFuns.isKey(obj.Class)
            predFun = predictionFuns(obj.Class);
        else
            % Fallback to generic vehicle model for unknown classes
            predFun = predictionFuns('vehicle fallback');
        end

        % Predict next state
        nextState = predFun(currentState, dt);

        % Store predicted state
        predictions.(char(objID)).Positions(step, :) = nextState(1:2);
        predictions.(char(objID)).Velocities(step, :) = nextState(3:4);

        % Update current state for next iteration
        currentState = nextState;
    end
end

%% Uncertainty Quantification (Basic Implementation)
% In a full system, this would be handled by a dedicated uncertainty module
% For now, we'll add simple uncertainty based on prediction horizon and object type

for i = 1:numel(detections)
    obj = detections(i);
    objID = char(obj.ID);

    % Base uncertainty increases with prediction horizon
    baseUncertainty = linspace(0.1, 1.0, numPredictionSteps+1);  // meters

    % Adjust based on object predictability
    unpredictabilityFactor = 1.0;
    switch obj.Class
        case 'pedestrian'
            unpredictabilityFactor = 2.0;  // Highly unpredictable
        case 'autorickshaw'
            unpredictabilityFactor = 1.8;  // Quite unpredictable
        case 'animal'
            unpredictabilityFactor = 3.0;  // Very unpredictable
        case 'pushcart'
            unpredictabilityFactor = 1.2;  // Somewhat predictable
        otherwise
            unpredictabilityFactor = 1.0;  // Default
    end

    predictions.(objID).Uncertainty = baseUncertainty * unpredictabilityFactor;
end

%% Alternative Prediction Approaches (Commented for Reference)
% 1. Neural Network Approaches:
%    - LSTM/GRU for sequence prediction
%    - Encoder-decoder architectures
%    - Attention mechanisms for interaction-aware prediction
%
% 2. Physics-Based Models:
%    - Social Force Model for pedestrians
%    - Cellular Automata for traffic flow
%    - Particle filters for uncertain motion
%
% 3. Intent-Based Models:
%    - Inverse Reinforcement Learning to infer driver intent
%    - Game-theoretic approaches for interactive scenarios
%    - Bayesian intent inference
%
% 4. Hybrid Approaches:
%    - Combine physics-based and learning-based methods
%    - Use MANEUVER-based approach with learned maneuver probabilities

%% Visualization of Predictions
% Visualize predicted trajectories for a few sample objects

figure;
hold on;

% Plot current positions
currentPositions = vertcat(detections.Position);
scatter(currentPositions(:,1), currentPositions(:,2), 100, 'k', 'filled');
text(currentPositions(:,1)+1, currentPositions(:,2)+1, arrayfun(@char, {detections.ID}', 'UniformOutput', false));

% Plot predicted trajectories for first few objects
colors = lines(min(5, numel(detections)));
for i = 1:min(5, numel(detections))
    obj = detections(i);
    objID = char(obj.ID);

    if isfield(predictions, objID)
        predPos = predictions.(objID).Positions;
        plot(predPos(:,1), predPos(:,2), '-', 'Color', colors(i,:), 'LineWidth', 2);
        % Mark the end of prediction
        plot(predPos(end,1), predPos(end,2), 'o', 'Color', colors(i,:), 'MarkerSize', 8, 'MarkerFaceColor', colors(i,:));
    end
end

xlabel('X Position (m)');
ylabel('Y Position (m)');
title('Object Position Predictions');
legend('Current Position', 'Predicted Trajectories', 'Location', 'best');
grid on;
axis equal;
hold off;

%% Save Predictions
% Save predictions for use by planning system
save(fullfile(pwd, 'models', 'prediction', 'objectPredictions.mat'), 'predictions', 'detections');
fprintf('Prediction system complete. Results saved to models/prediction/objectPredictions.mat\n');

%% Helper Functions for Prediction Models
function nextState = predictVehicleIDM(currentState, dt, params)
    % Intelligent Driver Model (IDM) for longitudinal motion
    % Simplified version - assumes no leading vehicle for demonstration

    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    v = sqrt(vx^2 + vy^2);  % Current speed

    % IDD acceleration model
    % a = a * [1 - (v/v0)^delta - (s*/s)^2]
    % For simplification, we'll use a basic form

    % Desired acceleration toward v0
    aDesired = params.a * (1 - (v/params.v0)^4);

    % In a full implementation, we would subtract braking term due to lead vehicle
    % For now, just use desired acceleration
    acceleration = aDesired;

    % Update velocity
    vxNew = vx + acceleration * (vx/v) * dt;  % Preserve direction
    vyNew = vy + acceleration * (vy/v) * dt;

    % Ensure we don't exceed reasonable speeds
    speedNew = sqrt(vxNew^2 + vyNew^2);
    if speedNew > params.v0 * 1.2
        scale = params.v0 * 1.2 / speedNew;
        vxNew = vxNew * scale;
        vyNew = vyNew * scale;
    end

    % Update position
    xNew = x + vx * dt + 0.5 * acceleration * (vx/v) * dt^2;
    yNew = y + vy * dt + 0.5 * acceleration * (vy/v) * dt^2;

    nextState = [xNew yNew vxNew vyNew];
end

function nextState = predictAutorickshawManeuver(currentState, dt, params)
    % Autorickshaw-specific prediction with high lane-changing tendency

    % Start with basic IDM prediction
    nextState = predictVehicleIDM(currentState, dt, params);

    % Add random lateral perturbation to simulate frequent lane changes
    if rand < params.laneChangeProb * dt
        % Random lane change maneuver
        laneChangeDirection = randi([-1 1]) * 1;  % Left or right
        laneChangeAccel = 2.0;  // m/s^2 lateral acceleration

        % Apply lateral acceleration (simplified)
        % In reality, would need to convert to proper lateral dynamics
        vy = nextState(4);
        vx = nextState(3);
        speed = sqrt(vx^2 + vy^2);

        if speed > 0.1  // Avoid division by zero
            % Lateral direction (perpendicular to velocity)
            latX = -vy / speed;
            latY = vx / speed;

            % Apply lateral acceleration
            vxNew = nextState(3) + latX * laneChangeAccel * dt;
            vyNew = nextState(4) + latY * laneChangeAccel * dt;

            nextState(3:4) = [vxNew vyNew];
        end
    end

    nextState = [nextState(1:2) vxNew vyNew];
end

function nextState = predictPedestrianSocialForce(currentState, dt, params)
    % Social Force Model for pedestrian motion
    % Simplified version - in practice would include nearby obstacles and attractions

    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    v = sqrt(vx^2 + vy^2);

    % Desired velocity toward goal (simplified - random walk for demo)
    if rand < 0.1 * dt  // 10% chance to change direction per second
        theta = rand * 2 * pi;  // Random direction
        vDesired = params.v0;
        vxDesired = vDesired * cos(theta);
        vyDesired = vDesired * sin(theta);
    else
        vxDesired = vx;
        vyDesired = vy;
    end

    % Acceleration toward desired velocity
    tau = params.tau;
    ax = (vxDesired - vx) / tau;
    ay = (vyDesired - vy) / tau;

    % Add random noise (social force "fluctuations")
    ax = ax + params.sigma * randn;
    ay = ay + params.sigma * randn;

    % Update velocity
    vxNew = vx + ax * dt;
    vyNew = vy + ay * dt;

    % Update position
    xNew = x + vx * dt + 0.5 * ax * dt^2;
    yNew = y + vy * dt + 0.5 * ay * dt^2;

    nextState = [xNew yNew vxNew vyNew];
end

function nextState = predictCyclistHybrid(currentState, dt)
    % Hybrid model for cyclists: behaves like vehicle but with more flexibility
    % For simplicity, we'll use a vehicle model with higher lateral agility

    % Use vehicle parameters but with modified characteristics
    bikeParams = struct(
        'v0', 8,              % Typical cycling speed
        'T', 1.0,
        'a', 2.0,             % Good acceleration
        'b', 2.5,
        's0', 0.5,
        'laneChangeProb', 0.05  % More lane changes than cars
    );

    nextState = predictVehicleIDM(currentState, dt, bikeParams);

    return;
end

function nextState = predictSlowMovingObject(currentState, dt)
    % Model for slow-moving objects like pushcarts
    % Assume nearly constant low speed with small random variations

    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    v = sqrt(vx^2 + vy^2);

    # Speed regulation around typical pushcart speed
    vDesired = 1.5;  // m/s
    if v > vDesired + 0.5
        # Slow down
        a = -0.5;
    elseif v < vDesired - 0.5
        # Speed up
        a = 0.5;
    else
        # Maintain speed
        a = 0;
    end

    # Apply acceleration in direction of motion
    if v > 0.1
        vxNew = vx + a * (vx/v) * dt;
        vyNew = vy + a * (vy/v) * dt;
    else
        vxNew = vx;
        vyNew = vy;
    end

    # Add small random perturbations
    vxNew = vxNew + 0.2 * randn * dt;
    vyNew = vyNew + 0.2 * randn * dt;

    # Update position
    xNew = x + vx * dt + 0.5 * a * (vx/v) * dt^2;
    yNew = y + vy * dt + 0.5 * a * (vy/v) * dt^2;

    nextState = [xNew yNew vxNew vyNew];
end

function nextState = predictAnimalRandomWalk(currentState, dt, params)
    % Random walk model for animal movement
    % Animals can change direction unpredictably

    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    v = sqrt(vx^2 + vy^2);

    # Occasionally change direction completely
    if rand < params.turnProb * dt
        # Pick random new direction and speed
        theta = rand * 2 * pi;
        vNew = params.v0 * (0.5 + rand);  // Vary speed around v0
        vxNew = vNew * cos(theta);
        vyNew = vNew * sin(theta);
    else
        # Continue with small perturbations
        vxNew = vx + 0.5 * randn * dt;
        vyNew = vy + 0.5 * randn * dt;

        # Apply speed regulation toward v0
        vCurrent = sqrt(vxNew^2 + vyNew^2);
        if vCurrent > 0
            vxNew = vxNew * (params.v0 / max(vCurrent, 0.1));
            vyNew = vyNew * (params.v0 / max(vCurrent, 0.1));
        end
    end

    # Update position
    xNew = x + vx * dt + 0.5 * ((vxNew-vx)/dt) * dt^2;
    yNew = y + vy * dt + 0.5 * ((vyNew-vy)/dt) * dt^2;

    nextState = [xNew yNew vxNew vyNew];
end

function detections = createSyntheticDetections()
    % Create synthetic detection results for demonstration
    % In a real system, this would come from the perception system

    detections = struct();

    % Create a few sample detections of different types
    % Car
    detections(1) = struct(...
        'ID', 'obj1', ...
        'Class', 'car', ...
        'Position', [10 0], ...
        'Velocity', [5 0], ...
        'Dimensions', [4.5 1.8 1.5], ...
        'Timestamp', 0);

    % Pedestrian
    detections(2) = struct(...
        'ID', 'obj2', ...
        'Class', 'pedestrian', ...
        'Position', [5 -2], ...
        'Velocity', [0 1.4], ...
        'Dimensions', [0.5 0.5 1.7], ...
        'Timestamp', 0);

    % Autorickshaw
    detections(3) = struct(...
        'ID', 'obj3', ...
        'Class', 'autorickshaw', ...
        'Position', [15 1], ...
        'Velocity', [4 0.5], ...
        'Dimensions', [2.5 1.0 1.8], ...
        'Timestamp', 0);

    % Bicycle
    detections(4) = struct(...
        'ID', 'obj4', ...
        'Class', 'bicycle', ...
        'Position', [8 -1.5], ...
        'Velocity', [3 0], ...
        'Dimensions', [1.8 0.6 1.0], ...
        'Timestamp', 0);

    % Animal
    detections(5) = struct(...
        'ID', 'obj5', ...
        'Class', 'animal', ...
        'Position', [20 3], ...
        'Velocity', [1 -1], ...
        'Dimensions', [1.5 1.5 1.0], ...
        'Timestamp', 0);
end

function points = vertix(pointsCell)
    if isempty(pointsCell)
        points = zeros(0,2);
        return;
    end
    points = [pointsCell{:}];
end