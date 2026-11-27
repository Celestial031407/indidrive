%% Uncertainty Quantification for Motion Predictions in Indian Road Conditions
% This script implements uncertainty quantification techniques for predicting
% the future motions of various road users in challenging Indian traffic
% conditions.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Uncertainty Quantification Overview
% Uncertainty in motion predictions arises from:
% 1. Sensor noise and detection errors
% 2. Model inaccuracies and simplifications
% 3. Unpredictable behavior of road users (especially pedestrians, animals)
% 4. Environmental factors (weather, lighting, road conditions)
% 5. Interaction uncertainties (how other agents will behave)

% We implement a layered approach:
% 1. Aleatoric uncertainty: Irreducible uncertainty due to inherent randomness
% 2. Epistemic uncertainty: Uncertainty due to lack of knowledge (reducible with more data)
% 3. Predictive uncertainty: Combined uncertainty for decision making

%% Load Prediction Results
% Load predictions from the prediction system
predictionPath = fullfile(pwd, 'models', 'prediction', 'objectPredictions.mat');
if exist(predictionPath, 'file')
    load(predictionPath);
    fprintf('Loaded prediction results.\n');
else
    fprintf('Prediction results not found. Please run the prediction system first.\n');
    return;
end

% Load detection results for additional context
detectionPath = fullfile(pwd, 'models', 'perception', 'objectTracks.mat');
if exist(detectionPath, 'file')
    load(detectionPath);
    fprintf('Loaded detection results.\n');
else
    fprintf('Detection results not found. Using predictions only.\n');
    detections = struct();
end

%% Uncertainty Sources and Modeling
% Different uncertainty sources for different agent types

% Define uncertainty parameters for different object classes
uncertaintyParams = containers.Map;
% Format: [baseUncertainty, growthRate, uncertaintyCap, unpredictabilityFactor]

% Cars: relatively predictable
uncertaintyParams('car') = [0.05, 0.1, 2.0, 1.0];  // [m, m/s^2, m, factor]

% Trucks/Buses: similar to cars but larger vehicles
uncertaintyParams('truck') = [0.07, 0.12, 2.5, 1.0];
uncertaintyParams('bus') = [0.07, 0.12, 2.5, 1.0];

% Autorickshaws: high unpredictability
uncertaintyParams('autorickshaw') = [0.1, 0.3, 3.0, 2.0];

% Pedestrians: highly unpredictable
uncertaintyParams('pedestrian') = [0.15, 0.4, 4.0, 2.5];

% Bicycles: moderate unpredictability
uncertaintyParams('bicycle') = [0.08, 0.2, 2.5, 1.5];

% Pushcarts: low speed but can be unpredictable
uncertaintyParams('pushcart') = [0.06, 0.15, 2.0, 1.2];

% Animals: very unpredictable
uncertaintyParams('animal') = [0.2, 0.5, 5.0, 3.0];

% Default for unknown classes
uncertaintyParams('default') = [0.1, 0.2, 3.0, 1.5];

%% Uncertainty Quantification Methods
% We implement multiple approaches and combine them

% Method 1: Parametric Uncertainty Growth
% Uncertainty grows predictably with time based on motion model characteristics

% Method 2: Residual-Based Uncertainty
% If we have ground truth data, we can learn uncertainty from prediction errors

% Method 3: Ensemble Methods
% Run multiple predictions with perturbed inputs/models and compute spread

% Method 4: Bayesian Approaches
% Maintain belief distributions over possible future states

% Method 5: Uncertainty from Perception
% Propagate uncertainty from detection and tracking stages

%% Main Uncertainty Quantification Loop
% Compute uncertainty for each predicted trajectory

for i = 1:numel(detections)
    obj = detections(i);
    objID = char(obj.ID);

    % Get uncertainty parameters for this object class
    if uncertaintyParams.isKey(obj.Class)
        params = uncertaintyParams(obj.Class);
    else
        params = uncertaintyParams('default');
    end

    baseUncert = params(1);      // Base uncertainty (m)
    growthRate = params(2);      // Uncertainty growth rate (m/s^2)
    uncertaintyCap = params(3);  // Maximum uncertainty (m)
    unpredictabilityFactor = params(4); // Multiplier for unpredictable agents

    % Get prediction trajectory
    predTrajectory = predictions.(objID);
    numSteps = numel(predTrajectory.Timestamps);

    % Initialize uncertainty arrays
    positionUncertainty = zeros(numSteps, 1);  // Standard deviation in position (m)
    velocityUncertainty = zeros(numSteps, 1);  // Standard deviation in velocity (m/s)
    covarianceMatrix = zeros(numSteps, 2, 2);  // 2D position covariance

    % Compute uncertainty at each time step
    for step = 1:numSteps
        t = predTrajectory.Timestamps(step) - predTrajectory.Timestamps(1);  // Time since prediction start

        % Base uncertainty grows quadratically with time (constant acceleration uncertainty model)
        % σ(t) = σ0 + 0.5 * α * t^2
        % where α is uncertainty growth rate related to acceleration uncertainty
        timeUncertainty = baseUncert + 0.5 * growthRate * t^2;

        % Apply unpredictability factor
        timeUncertainty = timeUncertainty * unpredictabilityFactor;

        % Apply uncertainty cap
        timeUncertainty = min(timeUncertainty, uncertaintyCap);

        positionUncertainty(step) = timeUncertainty;

        % Velocity uncertainty grows linearly with time
        % σ_v(t) = σ_v0 + β * t
        velocityUncertainty(step) = baseUncert * 0.1 + growthRate * t * unpredictabilityFactor;
        velocityUncertainty(step) = min(velocityUncertainty(step), uncertaintyCap * 0.5);  // Cap velocity uncertainty

        % Create covariance matrix (assuming isotropic uncertainty for simplicity)
        % In a full implementation, this would consider direction of motion
        stdPos = positionUncertainty(step);
        stdVel = velocityUncertainty(step);
        covarianceMatrix(step, :, :) = [stdPos^2 0; 0 stdVel^2];
    end

    % Store uncertainty in the predictions structure
    predictions.(objID).PositionUncertainty = positionUncertainty;
    predictions.(objID).VelocityUncertainty = velocityUncertainty;
    predictions.(objID).CovarianceMatrix = covarianceMatrix;

    % Also compute derived uncertainty metrics
    predictions.(objID).UncertaintyEntropy = computeUncertaintyEntropy(covarianceMatrix);
    predictions.(objID).ConfidenceInterval95 = computeConfidenceInterval(covarianceMatrix, 0.95);
end

%% Advanced Uncertainty Techniques (Commented for Reference)
% 1. Monte Carlo Dropout
%    - Use dropout at inference time to sample from predictive distribution
%    - Works with neural network-based predictors
%
% 2. Deep Ensembles
%    - Train multiple instances of the same model with different initializations
%    - Compute variance across ensemble members
%
% 3. Variational Inference
%    - Maintain approximate posterior distributions over model parameters
%    - Propagate uncertainty through Bayesian neural networks
%
% 4. Gaussian Processes
%    - Naturally provide uncertainty estimates with predictions
%    - Computationally expensive but principled
%
% 5. Conformal Prediction
%    - Provides prediction intervals with guaranteed coverage
%    - Distribution-free uncertainty quantification
%
% 6. Uncertainty Decomposition
%    - Separate aleatoric (data) and epistemic (model) uncertainty
%    - Useful for deciding whether to collect more data or improve model

%% Uncertainty-Aware Prediction Refinement
% Use uncertainty estimates to improve predictions

% Method 1: Uncertainty-Weighted Smoothing
% Give less weight to uncertain predictions when filtering/smoothing

% Method 2: Adaptive Horizon Prediction
% Reduce prediction horizon for highly uncertain agents
% Increase horizon for predictable agents when resources allow

% Method 3: Uncertainty-Based Model Switching
% Switch between simple and complex models based on uncertainty levels
% Use simple models when uncertainty is high (less to gain from complexity)
% Use complex models when uncertainty is low (can benefit from accuracy)

%% Visualization of Uncertainty
% Visualize uncertainty bounds for sample trajectories

figure;
hold on;

% Plot a few sample trajectories with uncertainty bounds
colors = lines(min(4, numel(detections)));
for i = 1:min(4, numel(detections))
    obj = detections(i);
    objID = char(obj.ID);

    if isfield(predictions, objID) && isfield(predictions.(objID), 'PositionUncertainty')
        predPos = predictions.(objID).Positions;
        uncertainty = predictions.(objID).PositionUncertainty;
        times = predictions.(objID).Timestamps;

        % Convert uncertainty to spatial uncertainty (assuming constant velocity)
        % This is simplified - in practice would propagate properly
        timeOffset = times - times(1);
        spatialUncertainty = uncertainty + 0.5 * uncertainty * timeOffset;  // Rough approximation

        % Plot trajectory
        plot(predPos(:,1), predPos(:,2), '-', 'Color', colors(i,:), 'LineWidth', 2);

        % Plot uncertainty bounds (simplified as circular bands)
        % For better visualization, we'll show confidence ellipses at key points
        numPts = min(5, numel(predPos));
        idx = linspace(1, numel(predPos), numPts);
        idx = round(idx);

        for j = 1:numel(idx)
            k = idx(j);
            pos = predPos(k, :);
            std = sqrt(predictions.(objID).CovarianceMatrix(k, 1, 1));  // X uncertainty
            % For simplicity, show as circle - in reality would be ellipse based on covariance
            visUncertainty = max(uncertainty(k), 0.1);  // Minimum visibility
            visUncertainty = min(visUncertainty, 2);    // Maximum for clarity

            % Draw circle
            theta = linspace(0, 2*pi, 20);
            circleX = pos(1) + visUncertainty * cos(theta);
            circleY = pos(2) + visUncertainty * sin(theta);
            plot(circleX, circleY, '--', 'Color', colors(i,:), 'LineWidth', 1);
        end

        % Label the object
        text(predPos(1,1)+1, predPos(1,2)+1, char(obj.Class), ...
            'FontWeight', 'bold', 'Color', colors(i,:));
    end
end

% Plot current detections
if ~isempty(detections)
    currentPositions = vertcat(detections.Position);
    scatter(currentPositions(:,1), currentPositions(:,2), 100, 'k', 'x');
end

xlabel('X Position (m)');
ylabel('Y Position (m)');
title('Predicted Trajectories with Uncertainty Bounds');
legend('Trajectories', 'Uncertainty Samples', 'Current Detections', 'Location', 'best');
grid on;
axis equal;
hold off;

%% Save Uncertainty-Enhanced Predictions
% Save the predictions with uncertainty information
save(fullfile(pwd, 'models', 'prediction', 'objectPredictionsWithUncertainty.mat'), ...
    'predictions', 'detections');
fprintf('Uncertainty quantification complete. Results saved to models/prediction/objectPredictionsWithUncertainty.mat\n');

%% Helper Functions
function entropy = computeUncertaintyEntropy(covarianceMatrices)
    % Compute differential entropy of Gaussian distributions
    % For 2D Gaussian: h = 0.5 * log((2πe)^2 * det(Σ)) = log(2πe) + 0.5 * log(det(Σ))
    numSteps = size(covarianceMatrices, 1);
    entropy = zeros(numSteps, 1);

    for i = 1:numSteps
        Sigma = covarianceMatrices(i, :, :);
        detSigma = det(Sigma);
        if detSigma > 0
            entropy(i) = log(2*pi*exp(1)) + 0.5 * log(detSigma);
        else
            entropy(i) = -inf;  % Undefined for singular matrix
        end
    end
end

function confInterval = computeConfidenceInterval(covarianceMatrices, confidenceLevel)
    % Compute confidence intervals for 2D Gaussian distributions
    % Returns radius of circle containing confidenceLevel probability
    % For 2D Gaussian, this involves chi-squared distribution
    numSteps = size(covarianceMatrices, 1);
    confInterval = zeros(numSteps, 1);

    % Chi-squared value for 2 degrees of freedom
    % This is approximate - exact computation requires chi2inv
    chi2Val = chi2inv(confidenceLevel, 2);  // Requires Statistics Toolbox

    for i = 1:numSteps
        Sigma = covarianceMatrices(i, :, :);
        detSigma = det(Sigma);
        if detSigma > 0
            % Radius of circle containing confidenceLevel probability
            confInterval(i) = sqrt(chi2Val * detSigma);
        else
            confInterval(i) = inf;  // Unbounded if singular
        end
    end
end

% Fallback if Statistics Toolbox not available
function val = chi2inv(p, df)
    % Approximate inverse chi-squared for common values
    % This is a simplified implementation - use Statistics Toolbox if available
    if df == 2
        if abs(p - 0.95) < 0.01
            val = 5.991;  % Chi2(2, 0.95)
        elseif abs(p - 0.99) < 0.01
            val = 9.210;  % Chi2(2, 0.99)
        elseif abs(p - 0.90) < 0.01
            val = 4.605;  % Chi2(2, 0.90)
        else
            % Linear approximation in log space
            val = exp(log(0.001) + (p-0.001)/(0.999-0.001)*(log(10.597)-log(0.001)));
        end
    else
        % Default approximation
        val = df * (1 - 2/(9*df) + sqrt(2/(9*df)) * tinv((p+1)/2, df-1))^3;
    end
end

function val = tinv(p, df)
    % Approximate inverse t-distribution
    % Simplified implementation
    if df == 1
        val = tan(pi*(p-0.5));
    elseif df == 2
        val = 2 * t / sqrt(2 - t^2) where t = 2*(p-0.5);
    else
        % Use normal approximation for high df
        if df > 30
            val = norminv(p);
        else
            % Simple interpolation
            val = norminv(p) * sqrt(df/(df-2*norminv(p)^2));
        end
    end
end