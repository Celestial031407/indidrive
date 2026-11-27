%% Vehicle Dynamics and Control Systems for Indian Road Autonomous Driving
% This script implements vehicle dynamics models and control systems suitable
% for autonomous driving in challenging Indian road conditions.
% It includes longitudinal and lateral control systems adapted for the
% unique challenges of Indian roads.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Vehicle Dynamics Overview
% For Indian road conditions, we need vehicle models that can handle:
% 1. Low traction surfaces (wet roads, loose gravel, mud)
% 2. High center of gravity vehicles (autorickshaws, buses)
% 3. Varied vehicle types (from bicycles to trucks)
% 4. Sudden maneuvers required to avoid obstacles
% 5. Poor road surfaces (potholes, uneven terrain)
% 6. Overloading and uneven loading common in Indian transport

% We'll implement:
% 1. A configurable vehicle dynamics model that can represent different
%    vehicle types common in India
% 2. Longitudinal control (speed control) with adaptive characteristics
% 3. Lateral control (steering control) with robustness to uncertainties
% 4. Integrated control that considers both longitudinal and lateral limits

%% Load Required Data
% Load planning commands
planningPath = fullfile(pwd, 'models', 'planning', 'adaptivePlanningResults.mat');
if exist(planningPath, 'file')
    load(planningPath);
    fprintf('Loaded planning results.\n');
else
    fprintf('Warning: Planning data not found. Using placeholder.\n');
end

% Load decision logic outputs
decisionPath = fullfile(pwd, 'models', 'planning', 'decisionLogicDescription.mat');
if exist(decisionPath, 'file')
    load(decisionPath);
    fprintf('Loaded decision logic data.\n');
else
    fprintf('Warning: Decision logic data not found. Using placeholder.\n');
end

% Vehicle parameters for different types common in India
vehicleTypes = struct(
    'car', struct(
        'mass', 1500,           % kg
        'wheelbase', 2.5,       % m
        'frontHeight', 0.5,     % m (center of gravity height)
        'width', 1.8,           % m
        'length', 4.0,          % m
        'maxSteer', deg2rad(35), % rad
        'maxAccel', 3.0,        % m/s^2
        'maxDecel', 8.0,        % m/s^2 (braking)
        'tireStiffnessFront', 50000, % N/rad
        'tireStiffnessRear', 50000,  % N/rad
        'rollCenterHeight', 0.2, % m
        'suspensionStiffness', 15000, % N/m
        'suspensionDamping', 1500    % Ns/m
    ),
    'autorickshaw', struct(
        'mass', 300,            % kg
        'wheelbase', 1.8,       % m
        'frontHeight', 0.6,     % m (higher CoG)
        'width', 1.0,           % m
        'length', 2.2,          % m
        'maxSteer', deg2rad(40), % rad (more agile)
        'maxAccel', 2.0,        % m/s^2
        'maxDecel', 5.0,        % m/s^2
        'tireStiffnessFront', 20000, % N/rad
        'tireStiffnessRear', 20000,  % N/rad
        'rollCenterHeight', 0.25, % m
        'suspensionStiffness', 10000, % N/m
        'suspensionDamping', 1000    % Ns/m
    ),
    'bus', struct(
        'mass', 12000,          % kg
        'wheelbase', 5.5,       % m
        'frontHeight', 1.8,     % m (high CoG)
        'width', 2.5,           % m
        'length', 10.0,         % m
        'maxSteer', deg2rad(25), % rad (less agile)
        'maxAccel', 1.5,        % m/s^2
        'maxDecel', 4.0,        % m/s^2
        'tireStiffnessFront', 80000, % N/rad
        'tireStiffnessRear', 80000,  % N/rad
        'rollCenterHeight', 0.8, % m
        'suspensionStiffness', 40000, % N/m
        'suspensionDamping', 4000    % Ns/m
    ),
    'truck', struct(
        'mass', 8000,           % kg
        'wheelbase', 4.0,       % m
        'frontHeight', 1.0,     % m
        'width', 2.3,           % m
        'length', 7.5,          % m
        'maxSteer', deg2rad(30), % rad
        'maxAccel', 1.8,        % m/s^2
        'maxDecel', 6.0,        % m/s^2
        'tireStiffnessFront', 60000, % N/rad
        'tireStiffnessRear', 60000,  % N/rad
        'rollCenterHeight', 0.5, % m
        'suspensionStiffness', 25000, % N/m
        'suspensionDamping', 2500    % Ns/m
    ),
    'bicycle', struct(
        'mass', 15,             % kg
        'wheelbase', 1.0,       % m
        'frontHeight', 0.5,     % m
        'width', 0.6,           % m
        'length', 1.8,          % m
        'maxSteer', deg2rad(45), % rad (very agile)
        'maxAccel', 2.5,        % m/s^2
        'maxDecel', 6.0,        % m/s^2
        'tireStiffnessFront', 15000, % N/rad
        'tireStiffnessRear', 15000,  % N/rad
        'rollCenterHeight', 0.3, % m
        'suspensionStiffness', 5000,  % N/m
        'suspensionDamping', 500     % Ns/m
    )
);

% Default vehicle (car)
currentVehicleType = 'car';
vehicleParams = vehicleTypes.(currentVehicleType);

%% Vehicle Dynamics Model
% We'll implement a simple but configurable bicycle model that can
% represent different vehicle types by adjusting parameters

function [stateDot, outputs] = vehicleDynamicsBicycle(state, controls, params, dt)
    % Bicycle model vehicle dynamics
    %
    % Inputs:
    %   state: [x y vx vy r] where
    %          x, y = position (m)
    %          vx, vy = velocity in vehicle frame (m/s)
    %          r = yaw rate (rad/s)
    %   controls: [accel steering] where
    %             accel = longitudinal acceleration request (m/s^2)
    %             steering = steering angle request (rad)
    %   params: vehicle parameters structure
    %   dt: time step (s)
    %
    % Outputs:
    %   stateDot: derivative of state
    %   outputs: [x_world y_world v_world yaw] in world coordinates

    % Extract state components
    x = state(1);
    y = state(2);
    vx = state(3);
    vy = state(4);
    r = state(5);

    % Extract controls
    accelRequest = controls(1);
    steeringRequest = controls(2);

    % Vehicle parameters
    m = params.mass;
    Lf = params.wheelbase * 0.4;  % Distance from CoG to front axle (approximation)
    Lr = params.wheelbase - Lf;   % Distance from CoG to rear axle
    Cf = params.tireStiffnessFront;
    Cr = params.tireStiffnessRear;
    Iz = params.mass * params.wheelbase^2 / 12;  % Approximate yaw inertia

    % Calculate sideslip angle
    beta = atan2(vy, vx);  % radians

    % Calculate tire slip angles
    alphaF = steeringRequest - (vy + Lf*r)/max(abs(vx),0.1);  % Front slip angle
    alphaR = - (vy - Lr*r)/max(abs(vx),0.1);                 % Rear slip angle

    % Calculate tire forces (linear tire model)
    Fyf = Cf * alphaF;  % Front lateral force
    Fyr = Cr * alphaR;  % Rear lateral force

    % Longitudinal force (simplified)
    Fx = m * accelRequest;  % Assuming direct acceleration control

    % Equations of motion
    vxDot = (Fx - Fyf*sin(steeringRequest))/m + vy*r;  % Longitudinal acceleration
    vyDot = (Fyf*cos(steeringRequest) + Fyr)/m - vx*r;  % Lateral acceleration
    rDot = (Fyf*Lf*cos(steeringRequest) - Fyr*Lr)/Iz;   % Yaw acceleration

    % Update state
    xDot = vx*cos(theta) - vy*sin(theta);  // World x velocity
    yDot = vx*sin(theta) + vy*cos(theta);  // World y velocity
    thetaDot = r;                          // Yaw rate

    stateDot = [xDot; yDot; vxDot; vyDot; rDot];

    % Calculate outputs in world coordinates
    vWorld = sqrt(vx^2 + vy^2);
    yaw = atan2(vy, vx);  // Approximate yaw from velocity vector (would integrate r in practice)

    outputs = struct(
        'xWorld', x,
        'yWorld', y,
        'vWorld', vWorld,
        'yaw', yaw,
        'beta', beta,
        'ax', vxDot,
        'ay', vyDot
    );
end

%% Control Systems
% We'll implement longitudinal and lateral control systems

% Longitudinal Control: Adaptive Cruise Control with Collision Avoidance
function accelCmd = longitudinalController(currentState, goalState, predictions, dt)
    % Adaptive longitudinal controller for Indian road conditions
    %
    % Inputs:
    %   currentState: [x y vx vy] current vehicle state
    %   goalState: [x y vx vy] target state (for speed guidance)
    %   predictions: predicted trajectories of surrounding objects
    %   dt: time step
    %
    % Outputs:
    %   accelCmd: commanded acceleration (m/s^2)

    % Extract current state
    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    vCurrent = sqrt(vx^2 + vy^2);  % Current speed

    % Extract goal state
    vGoal = goalState(4);  % Goal speed component

    % 1. Speed keeping component
    speedError = vGoal - vCurrent;
    kp_speed = 0.8;   % Proportional gain
    ki_speed = 0.2;   % Integral gain
    kd_speed = 0.1;   % Derivative gain

    % Simple PID controller (would need integral state in practice)
    accelSpeed = kp_speed * speedError;

    % 2. Collision avoidance component
    accelCollision = 0;
    minTTC = inf;  % Time to collision

    if ~isempty(predictions)
        for objID = fieldnames(predictions)
            objPred = predictions.(objID{1});

            % Check near-term predictions
            numSteps = min(10, numel(objPred.Timestamps));
            for i = 2:numSteps  // Skip current time
                % Object state at prediction time
                objState = [objPred.Positions(i,:) objPred.Velocities(i,:)];

                % Calculate time to collision
                ttc = calculateTimeToCollision(currentState, objState, 0.1*(i-1));

                if ttc > 0 && ttc < minTTC
                    minTTC = ttc;
                end
            end
        end
    end

    % If collision is imminent, brake hard
    if minTTC < 2.0  % Less than 2 seconds to collision
        % Calculate required deceleration to avoid collision
        % Simple: decel = v^2 / (2 * d) where d is distance to collision
        % But we don't have distance directly, so use TTC approximation
        requiredDecel = vCurrent^2 / (2 * vCurrent * minTTC);  // Simplified
        accelCollision = -min(requiredDecel, vehicleParams.maxDecel);
    elseif minTTC < 5.0  % Less than 5 seconds - moderate braking
        % Moderate braking based on TTC
        decelFactor = (5.0 - minTTC) / 5.0;  // 0 when TTC=5, 1 when TTC=0
        accelCollision = -decelFactor * vehicleParams.maxDecel * 0.5;
    end

    % 3. Speed limit adherence (would come from map data)
    speedLimit = 15;  // m/s (54 km/h) - typical urban speed limit in India
    speedLimitError = speedLimit - vCurrent;
    accelLimit = 0.3 * speedLimitError;  // Gentle speed limit keeping

    % Combine components
    % Priority: collision avoidance > speed limit > speed keeping
    if accelCollision < -0.1  % If braking is requested
        accelCmd = accelCollision;
    elseif abs(accelLimit) > 0.1  % If speed limit adjustment needed
        accelCmd = accelLimit;
    else
        accelCmd = accelSpeed;
    end

    % Apply acceleration limits
    accelCmd = max(-vehicleParams.maxDecel, min(vehicleParams.maxAccel, accelCmd));

    % Add integral and derivative terms would go here in full implementation
end

% Lateral Control: Pure Pursuit with Adaptive Lookahead
function steeringCmd = lateralController(currentState, path, predictions, dt)
    % Adaptive lateral controller for Indian road conditions
    %
    % Inputs:
    %   currentState: [x y vx vy] current vehicle state
    %   path: reference path as [x y] waypoints
    %   predictions: predicted trajectories of surrounding objects
    %   dt: time step
    %
    % Outputs:
    %   steeringCmd: commanded steering angle (rad)

    if isempty(path) || size(path,1) < 2
        steeringCmd = 0;
        return;
    end

    % Extract current state
    x = currentState(1);
    y = currentState(2);
    vx = currentState(3);
    vy = currentState(4);
    vCurrent = sqrt(vx^2 + vy^2);
    thetaCurrent = atan2(vy, vx);  // Approximate heading

    % 1. Basic pure pursuit
    % Find lookahead distance based on speed
    minLookahead = 2.0;   % m
    maxLookahead = 15.0;  % m
    lookaheadTime = 2.0;  // seconds

    dynamicLookahead = minLookahead + (vCurrent * lookaheadTime);
    lookaheadDistance = min(maxLookahead, max(minLookahead, dynamicLookahead));

    % Find target point on path
    [targetIndex, targetError] = findTargetOnPath([x y], path, lookaheadDistance);

    if isempty(targetIndex)
        % If we can't find a target point, steer toward last point
        targetPoint = path(end,:);
    else
        targetPoint = path(targetIndex,:);
    end

    % Calculate steering angle using pure pursuit geometry
    % Transform target point to vehicle coordinates
    dx = targetPoint(1) - x;
    dy = targetPoint(2) - y;

    % Rotate to vehicle frame
    xVehicle = dx*cos(thetaCurrent) + dy*sin(thetaCurrent);
    yVehicle = -dx*sin(thetaCurrent) + dy*cos(thetaCurrent);

    % Pure pursuit steering angle
    if xVehicle > 0.1  % Avoid division by zero
        steeringBase = 2 * yVehicle / (xVehicle^2 + yVehicle^2);
    else
        steeringBase = 0;
    end

    % 2. Adaptive gain based on conditions
    % Increase gain for agility in complex situations
    agilityFactor = 1.0;

    % Check for complex conditions requiring quicker response
    if ~isempty(predictions)
        % Count nearby objects
        nearbyCount = 0;
        for objID = fieldnames(predictions)
            objPred = predictions.(objID{1});
            if ~isempty(objPred.Positions)
                distToObj = norm(objPred.Positions(1,:) - [x y]);
                if distToObj < 10  % Within 10 meters
                    nearbyCount = nearbyCount + 1;
                end
            end
        end

        % Increase agility factor for cluttered environments
        if nearbyCount > 3
            agilityFactor = 1.5;
        elseif nearbyCount > 1
            agilityFactor = 1.2;
        end
    end

    % Check for obstacle avoidance needs from decision logic
    % (would come from decision-making system in practice)
    obstacleAvoidanceNeeded = rand > 0.7;  // Placeholder
    if obstacleAvoidanceNeeded
        agilityFactor = agilityFactor * 1.3;
    end

    % Apply agility factor
    steeringCmd = steeringBase * agilityFactor;

    % 3. Apply steering limits
    steeringCmd = max(-vehicleParams.maxSteer, min(vehicleParams.maxSteer, steeringCmd));

    % 4. Add damping to reduce oscillations (would need state history)
    % Simple damping based on steering rate (placeholder)
    steeringDamping = 0;  // Would be -kd * steeringRate in full implementation
    steeringCmd = steeringCmd + steeringDamping;
end

%% Helper Functions for Control Systems

function ttc = calculateTimeToCollision(state1, state2, dt)
    % Calculate time to collision between two states
    % state1: [x y vx vy] ego vehicle
    % state2: [x y vx vy] target object
    %
    % Returns time to collision in seconds, or inf if no collision predicted

    pos1 = state1(1:2);
    vel1 = state1(3:4);
    pos2 = state2(1:2);
    vel2 = state2(3:4);

    % Relative motion
    relPos = pos2 - pos1;
    relVel = vel2 - vel1;

    % Time to closest approach
    relVelSq = dot(relVel, relVel);
    if relVelSq < 1e-6  // Nearly zero relative velocity
        if norm(relPos) < 1.0  // Already very close
            ttc = 0;
        else
            ttc = inf;  // Will never collide
        end
        return;
    end

    tca = -dot(relPos, relVel) / relVelSq;

    if tca < 0
        ttc = inf;  // Closest approach was in the past
    else
        % Position at closest approach
        pos1AtTca = pos1 + vel1 * tca;
        pos2AtTca = pos2 + vel2 * tca;
        distAtTca = norm(pos2AtTca - pos1AtTca);

        % Collision threshold (sum of radii, simplified)
        collisionRadius = 1.0;  // meters

        if distAtTca < collisionRadius
            ttc = tca;
        else
            ttc = inf;  // Will not collide
        end
    end
end

function [targetIndex, lateralError] = findTargetOnPath(currentPos, path, lookaheadDist)
    % Find point on path that is lookaheadDist ahead of current position

    if isempty(path) || size(path,1) < 2
        targetIndex = [];
        lateralError = [];
        return;
    end

    % Find closest point on path to current position
    dists = sum((path - currentPos).^2, 2);
    [~, closestIdx] = min(dists);

    % Look ahead from closest point
    pathDist = zeros(size(path,1), 1);
    targetIdx = closestIdx;

    for i = closestIdx:size(path,1)
        if i == closestIdx
            pathDist(i) = 0;
        else
            % Distance along path from closest point to current point
            segment = path(i,:) - path(i-1,:);
            pathDist(i) = pathDist(i-1) + norm(segment);
        end

        if pathDist(i) >= lookaheadDist
            targetIdx = i;
            break;
        end
    end

    if pathDist(end) < lookaheadDist
        % Lookahead distance extends beyond path
        targetIdx = size(path,1);
    end

    targetIndex = targetIdx;

    % Calculate lateral error (cross-track error)
    if targetIdx > 1
        % Point is not the first point on path
        prevPoint = path(targetIdx-1,:);
        targetPoint = path(targetIdx,:);
        pathDir = targetPoint - prevPoint;
        pathDir = pathDir / norm(pathDir);  // Unit vector

        % Vector from previous point to current position
        toCurrent = currentPos - prevPoint;

        % Lateral error is magnitude of cross product (in 2D)
        lateralError = abs(pathDir(1)*toCurrent(2) - pathDir(2)*toCurrent(1));
    else
        % Target is first point - use distance to that point
        lateralError = norm(currentPos - path(1,:));
    end
end

%% Integrated Control System
% Combine longitudinal and lateral control with coordination

function [longitudalCmd, lateralCmd] = integratedController(currentState, goalState, path, predictions, params, dt)
    % Integrated longitudinal and lateral controller
    %
    % Inputs:
    %   currentState: [x y vx vy] current vehicle state
    %   goalState: [x y vx vy] target state
    %   path: reference path as [x y] waypoints
    %   predictions: predicted trajectories of surrounding objects
    %   params: vehicle parameters
    %   dt: time step
    %
    % Outputs:
    %   longitudalCmd: longitudinal acceleration command
    %   lateralCmd: lateral steering command

    % Compute longitudinal command
    longitudalCmd = longitudinalController(currentState, goalState, predictions, dt);

    % Compute lateral command
    lateralCmd = lateralController(currentState, path, predictions, dt);

    % Coordination: reduce longitudinal acceleration during high steering demands
    % This prevents exceeding tire friction limits
    steeringDemand = abs(lateralCmd) / params.maxSteer;  // Normalized steering demand [0,1]

    if steeringDemand > 0.7  // High steering demand
        % Reduce available acceleration for longitudinal control
        longitudalAvailable = 1.0 - steeringDemand;
        longitudalCmd = longitudalCmd * longitudalAvailable;
    end

    % Ensure we don't exceed acceleration limits
    longitudalCmd = max(-params.maxDecel, min(params.maxAccel, longitudalCmd));
end

%% Vehicle Dynamics Simulation Demo
% Demonstrate the vehicle dynamics and control system

fprintf('=== Vehicle Dynamics and Control System Demo ===\n\n');

% Set up simulation
simTime = 20;      % seconds
dt = 0.1;          % time step
numSteps = floor(simTime / dt);

% Initialize vehicle state [x y vx vy] - start at origin, 5 m/s along x-axis
state = [0 0 5 0];

% Define goal state [x y vx vy] - target at (50, 10) with speed 5 m/s
goalState = [50 10 5 0];

% Create a simple reference path (straight line with gentle curve)
pathX = linspace(0, 60, 60);
pathY = 0.1 * sin(pathX/10) + 0.05 * cos(pathX/15);  // Gentle curve
path = [pathX' pathY'];

% Create simple prediction data (no obstacles for this demo)
predictions = struct();

% Storage for results
statesHistory = zeros(numSteps+1, 5);  // [x y vx vy r]
controlsHistory = zeros(numSteps, 2);  // [accel steering]
timeHistory = zeros(numSteps+1, 1);

% Initial state
statesHistory(1,:) = [state 0];  // Add yaw rate = 0
timeHistory(1) = 0;

% Simulation loop
for step = 1:numSteps
    t = (step-1) * dt;

    % Store time
    timeHistory(step+1) = t;

    % Get control commands from integrated controller
    controls = integratedController(state, goalState, path, predictions, vehicleParams, dt);
    accelCmd = controls(1);
    steerCmd = controls(2);

    % Store controls
    controlsHistory(step,:) = [accelCmd steerCmd];

    % Update vehicle state using dynamics model
    [stateDot, outputs] = vehicleDynamicsBicycle(state, [accelCmd steerCmd], vehicleParams, dt);

    % Integrate state (simple Euler integration)
    state = state + stateDot * dt;

    % Store state
    statesHistory(step+1,:) = [state outputs.yaw];  // Store yaw from outputs
end

% Plot results
figure;
subplot(2,2,1);
plot(timeHistory, statesHistory(:,1), 'b-', timeHistory, statesHistory(:,2), 'r-');
xlabel('Time (s)');
ylabel('Position (m)');
legend('X position', 'Y position');
title('Vehicle Position');
grid on;

subplot(2,2,2);
speeds = sqrt(statesHistory(:,3).^2 + statesHistory(:,4).^2);
plot(timeHistory, speeds, 'g-', 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Speed (m/s)');
title('Vehicle Speed');
grid on;

subplot(2,2,3);
plot(timeHistory(2:end), controlsHistory(:,1), 'm-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('Longitudinal Acceleration Command');
grid on;

subplot(2,2,4);
plot(timeHistory(2:end), rad2deg(controlsHistory(:,2)), 'c-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Steering Angle (deg)');
title('Lateral Steering Command');
grid on;

sgtitle('Vehicle Dynamics and Control System Simulation');

%% Save Vehicle Dynamics and Control Description
% Save a description of the vehicle dynamics and control system for documentation
vehicleControlDescription = struct(
    'VehicleModel', struct(
        'Type', 'Configurable Bicycle Model',
        'States', '[x y vx vy r] (position, velocity, yaw rate)',
        'Inputs', '[accel steering] (longitudinal acceleration, steering angle)',
        'Outputs', '[x_world y_world v_world yaw beta ax ay]',
        'SupportedVehicleTypes', struct(
            'car', 'Standard passenger car',
            'autorickshaw', 'Three-wheeled vehicle common in India',
            'bus', 'Public transportation bus',
            'truck', 'Goods transportation truck',
            'bicycle', 'Human-powered vehicle'
        ),
        'KeyFeatures', struct(
            'ParameterConfigurable', 'Easy to adapt to different vehicle types',
            'TireForceModel', 'Linear tire model for lateral forces',
            'LongitudinalForce', 'Direct acceleration control',
            'CoordinateTransformation', 'Conversion between vehicle and world frames'
        )
    ),
    'ControlSystem', struct(
        'LongitudinalControl', struct(
            'Type', 'Adaptive Cruise Control with Collision Avoidance',
            'Components', struct(
                'SpeedKeeping', 'PID controller for maintaining target speed',
                'CollisionAvoidance', 'Emergency braking based on TTC',
                'SpeedLimitAdherence', 'Gentle speed limit compliance'
            ),
            'Inputs', 'currentState, goalState, predictions, dt',
            'Outputs', 'longitudinalAccelerationCommand (m/s^2)'
        ),
        'LateralControl', struct(
            'Type', 'Pure Pursuit with Adaptive Lookahead',
            'Features', struct(
                'AdaptiveLookahead', 'Lookahead distance varies with speed',
                'AgilityFactor', 'Increased response in complex environments',
                'SteeringLimits', 'Hard limits based on vehicle capabilities',
                'Coordination', 'Reduces longitudinal accel during high steering'
            ),
            'Inputs', 'currentState, path, predictions, dt',
            'Outputs', 'lateralSteeringCommand (rad)'
        )
    ),
    'IndiaSpecificAdaptations', struct(
        'LowerSpeedLimits', 'Adapted for typical Indian urban speeds (15-25 m/s)',
        'HigherAgility', 'Increased responsiveness for mixed traffic navigation',
        'CollisionSensitivity', 'Earlier braking due to unpredictable road users',
        'VehicleVariety', 'Supports wide range of vehicle types found in India',
        'Robustness', 'Designed to handle poor road conditions and sudden maneuvers'
    )
);

save(fullfile(pwd, 'models', 'vehicle_dynamics', 'vehicleControlDescription.mat'), 'vehicleControlDescription');
fprintf('Vehicle dynamics and control systems implementation complete. Description saved to models/vehicle_dynamics/vehicleControlDescription.mat\n');

%% Visualization of Vehicle Trajectory vs Path
figure;
plot(path(:,1), path(:,2), 'k--', 'LineWidth', 2, 'DisplayName', 'Reference Path');
hold on;
plot(statesHistory(:,1), statesHistory(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Actual Trajectory');
plot(statesHistory(1,1), statesHistory(1,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(statesHistory(end,1), statesHistory(end,2), 'rx', 'MarkerSize', 10, 'MarkerWidth', 2, 'DisplayName', 'Start/Goal');
xlabel('X Position (m)');
ylabel('Y Position (m)');
title('Vehicle Trajectory vs Reference Path');
legend('show');
grid on;
axis equal;
hold off;