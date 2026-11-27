%% Road Boundary and Lane Detection for Unstructured Indian Roads
% This script implements techniques for detecting road boundaries and lanes
% in challenging Indian road conditions where lane markings may be missing,
% unclear, or non-existent.

%% Initialization
clear; close all; clc;

% Add project paths
addpath(genpath(pwd));
addpath(genpath(fullfile(pwd, 'scripts')));

%% Approach Overview
% For Indian roads with poor or missing lane markings, we use a combination
% of techniques:
% 1. Edge-based boundary detection
% 2. Texture and color analysis for road vs. off-road distinction
% 3. Vanishing point estimation for road direction
% 4. Model-based fitting (parabolic/cubic curves)
% 5. Temporal filtering for stability
% 6. Mapping and prior knowledge integration

%% Load Test Image (for demonstration)
% In a real system, this would come from the camera sensor
testImagePath = fullfile(pwd, 'data', 'idd_dataset', 'sample_image.png');  % Placeholder
if exist(testImagePath, 'file')
    I = imread(testImagePath);
else
    % Create a synthetic test image for demonstration
    I = createSyntheticIndianRoadScene();
    fprintf('Using synthetic road scene for demonstration.\n');
end

% Convert to grayscale for processing
Igray = rgb2gray(I);
imsize = size(Igray);

%% Step 1: Preprocessing
% Enhance image for better boundary detection

% Contrast enhancement using CLAHE
claheObj = createAdaptHistEqualizer(Igray.NumDimensions);
Ienh = imadjust(Igray);

% Alternative: Histogram equalization
% Ienh = histeq(Igray);

% Noise reduction
Idenoised = medfilt2(Ienh, [3 3]);

%% Step 2: Edge Detection
% Detect edges that could represent road boundaries

% Canny edge detection with adaptive thresholds
lowThresh = graythresh(IDenoised) * 0.4;
highThresh = graythresh(IDenoised) * 0.6;
edges = edge(IDenoised, 'Canny', [lowThresh highThresh]);

% Alternative: Sobel or Prewitt for stronger edges
% edges = edge(IDenoised, 'Sobel');

% Morphological operations to clean up edges
se = strel('line', 3, 90);
edgesCleaned = imclose(edges, se);
edgesCleaned = bwareaopen(edgesCleaned, 50);  % Remove small artifacts

%% Step 3: Region of Interest (ROI) Definition
% Focus on the road area in front of the vehicle
% Typically a trapezoidal region representing the road ahead

% Define ROI vertices (adjust based on camera mounting and vehicle geometry)
% Format: [x1 y1; x2 y2; x3 y3; x4 y4] for a polygonal ROI
bottomLeft = [imsize(2)*0.1 imsize(1)*0.9];
topLeft = [imsize(2)*0.4 imsize(1)*0.6];
topRight = [imsize(2)*0.6 imsize(1)*0.6];
bottomRight = [imsize(2)*0.9 imsize(1)*0.9];
roiVertices = [bottomLeft; topLeft; topRight; bottomRight];

% Create mask and apply to edges
roiMask = poly2mask(roiVertices(:,1), roiVertices(:,2), imsize(1), imsize(2));
edgesRoi = edgesCleaned & roiMask;

%% Step 4: Edge Line Detection using Hough Transform
% Detect line segments that could represent lane boundaries

% Probabilistic Hough Transform to get line segments
lines = houghlines(edgesRoi, 'hough', hough(edgesRoi), ...
    'Threshold', 50, ...
    'MinLength', 30, ...
    'MaxGap', 10);

% Extract line segments
if ~isempty(lines)
    lineStart = vertix(lines.point1);
    lineEnd = vertix(lines.point2);
    detectedLines = [lineStart lineEnd];  % Each row: [x1 y1 x2 y2]
else
    detectedLines = zeros(0,4);
end

%% Step 5: Lane and Boundary Classification
% Classify detected lines as left boundary, right boundary, or lane markings

% Initialize outputs
leftBoundary = [];
rightBoundary = [];
laneMarkings = [];

if ~isempty(detectedLines)
    % Calculate line properties for classification
    for i = 1:size(detectedLines, 1)
        x1 = detectedLines(i,1);
        y1 = detectedLines(i,2);
        x2 = detectedLines(i,3);
        y2 = detectedLines(i,4);

        % Calculate line parameters
        slope = (y2 - y1) / (x2 - x1 + eps);  % Add eps to avoid division by zero
        intercept = y1 - slope * x1;

        % Calculate midpoint and angle
        midX = (x1 + x2) / 2;
        midY = (y1 + y2) / 2;
        angle = atan2(y2 - y1, x2 - x1) * 180 / pi;

        % Normalize angle to [0, 180) degrees
        if angle < 0
            angle = angle + 180;
        end

        % Classification logic for Indian roads:
        % 1. Vertical-ish lines near edges likely boundaries
        % 2. Horizontal-ish lines in middle likely lane markings
        % 3. Use position relative to vehicle center

        vehicleCenterX = imsize(2) / 2;

        % Classify based on position and orientation
        if abs(angle - 90) < 30  % Nearly vertical lines
            if midX < vehicleCenterX * 0.7  % Left side of image
                leftBoundary = [leftBoundary; detectedLines(i,:)];
            elseif midX > vehicleCenterX * 1.3  % Right side of image
                rightBoundary = [rightBoundary; detectedLines(i,:)];
            end
        elseif abs(angle) < 30 || abs(angle - 180) < 30  % Nearly horizontal
            laneMarkings = [laneMarkings; detectedLines(i,:)];
        end
    end
end

%% Step 6: Boundary Enhancement and Smoothing
% Improve boundary detection using additional cues

% Method 1: Color and texture analysis for road surface
% Road surfaces often have distinct texture and color properties

% Convert to LAB color space for better illumination invariance
Ilab = rgb2vec(I);
L = Ilab(:,:,1);
a = Ilab(:,:,2);
b = Ilab(:,:,3);

% Road surface often has characteristic LAB values
% This would need to be calibrated for specific conditions
roadTexture = edge(stdflt(L, [5 5]), 'sobel');  % Texture measure

% Method 2: Use of elevation information if available
% From stereo vision or LiDAR, we can get height information
% Road surface is typically smoother than surroundings

% Method 3: Temporal consistency
% Boundaries should be stable over short time periods

%% Step 7: Model-Based Fitting for Smooth Boundaries
% Fit curves to detected boundary points for smoother representation

% Function to fit polynomial to boundary points
function coeffs = fitBoundary(points, order)
    if isempty(points) || size(points, 1) < order + 1
        coeffs = [];
        return;
    end

    % Fit polynomial: y = c0 + c1*x + c2*x^2 + ... + cn*x^n
    X = [points(:,1).^(0:order)];
    coeffs = X \ points(:,2);
end

% Fit boundaries if we have enough points
if ~isempty(leftBoundary) && size(leftBoundary, 1) >= 2
    % Extract all boundary points
    leftPoints = [leftBoundary(:,1:2); leftBoundary(:,3:4)];
    leftPoints = unique(leftPoints, 'rows');  % Remove duplicates

    % Sort by x-coordinate for proper fitting
    [~, sortIdx] = sort(leftPoints(:,1));
    leftPoints = leftPoints(sortIdx, :);

    % Fit quadratic or cubic curve
    leftCoeffs = fitBoundary(leftPoints, 2);  % Quadratic fit
else
    leftCoeffs = [];
end

if ~isempty(rightBoundary) && size(rightBoundary, 1) >= 2
    rightPoints = [rightBoundary(:,1:2); rightBoundary(:,3:4)];
    rightPoints = unique(rightPoints, 'rows');
    [~, sortIdx] = sort(rightPoints(:,1));
    rightPoints = rightPoints(sortIdx, :);
    rightCoeffs = fitBoundary(rightPoints, 2);
else
    rightCoeffs = [];
end

%% Step 8: Temporal Filtering for Stability
% Apply filtering across frames to reduce jitter and improve persistence

% Initialize persistent variables for filtering (in real implementation)
% These would be maintained across function calls
persistent leftBoundaryHistory rightBoundaryHistory
if isempty(leftBoundaryHistory)
    leftBoundaryHistory = zeros(5, 3);  % Store last 5 frames [a b c] for y = ax^2 + bx + c
    rightBoundaryHistory = zeros(5, 3);
end

% Update history (simplified - in practice use weighted averaging)
if ~isempty(leftCoeffs)
    leftBoundaryHistory = [leftCoeffs; leftBoundaryHistory(1:end-1,:)];
    leftBoundarySmooth = mean(leftBoundaryHistory, 1);
else
    leftBoundarySmooth = [0 0 0];  % Invalid coefficients
end

if ~isempty(rightCoeffs)
    rightBoundaryHistory = [rightCoeffs; rightBoundaryHistory(1:end-1,:)];
    rightBoundarySmooth = mean(rightBoundaryHistory, 1);
else
    rightBoundarySmooth = [0 0 0];  % Invalid coefficients
end

%% Step 9: Confidence Estimation
% Estimate confidence in boundary detections for downstream use

% Factors affecting confidence:
% 1. Number of supporting edge points
% 2. Strength of edges
% 3. Consistency with expected road shape
% 4. Temporal stability
% 5. Agreement with other sensors (LiDAR, prior maps)

leftConfidence = computeBoundaryConfidence(leftBoundary, edgesRoi, leftBoundarySmooth);
rightConfidence = computeBoundaryConfidence(rightBoundary, edgesRoi, rightBoundarySmooth);

%% Step 10: Integration with Other Sensors
% Fuse visual boundary detection with other sensor data

% LiDAR: Look for sharp elevation changes at boundaries
% Map priors: Use GPS/map data for known road geometry
% V2I: Use infrastructure-to-vehicle communication if available

%% Visualization of Results
% Display the detected boundaries and lanes

figure;
subplot(1,2,1);
imshow(I);
title('Original Image');
hold on;
if ~isempty(leftBoundary)
    plot(leftBoundary(:,[1 3])', leftBoundary(:,[2 4])', 'g-', 'LineWidth', 2);
end
if ~isempty(rightBoundary)
    plot(rightBoundary(:,[1 3])', rightBoundary(:,[2 4])', 'r-', 'LineWidth', 2);
end
if ~isempty(laneMarkings)
    plot(laneMarkings(:,[1 3])', laneMarkings(:,[2 4])', 'b--', 'LineWidth', 1);
end
hold off;

subplot(1,2,2);
imshow(I);
title('Detected Boundaries with Model Fitting');
hold on;
% Plot smoothed boundaries
xValues = linspace(1, imsize(2), 100);
if all(leftBoundarySmooth ~= 0)
    yLeft = polyval(leftBoundarySmooth, xValues);
    plot(xValues, yLeft, 'g-', 'LineWidth', 3);
end
if all(rightBoundarySmooth ~= 0)
    yRight = polyval(rightBoundarySmooth, xValues);
    plot(xValues, yRight, 'r-', 'LineWidth', 3);
end
hold off;

%% Save Results
% Save detected boundaries for use by planning system
boundaryData = struct(
    'leftBoundary', leftBoundary,
    'rightBoundary', rightBoundary,
    'laneMarkings', laneMarkings,
    'leftCoeffs', leftCoeffs,
    'rightCoeffs', rightCoeffs,
    'leftBoundarySmooth', leftBoundarySmooth,
    'rightBoundarySmooth', rightBoundarySmooth,
    'leftConfidence', leftConfidence,
    'rightConfidence', rightConfidence,
    'timestamp', datetime('now')
);

save(fullfile(pwd, 'models', 'perception', 'roadBoundaries.mat'), 'boundaryData');
fprintf('Road boundary detection complete. Results saved to models/perception/roadBoundaries.mat\n');

%% Helper Functions
function Iout = createSyntheticIndianRoadScene()
    % Create a synthetic image representing an Indian road scene
    % For demonstration purposes when real data is not available

    Iout = zeros(480, 640, 3, 'uint8');

    % Sky
    Iout(1:120, :, :) = [135 206 235];  % Sky blue

    % Road surface (gray/brown typical of Indian roads)
    Iout(120:480, :, :) = [100 85 65];  % Brownish gray

    % Add some texture to road
    noise = uint8(randsample([-20 -10 0 10 20], [360 640 3], true));
    Iout(120:480, :, :) = max(0, min(255, double(Iout(120:480, :, :)) + double(noise)));

    % Add road boundaries (darker lines)
    Iout(120:480, 100:110, :) = [50 50 50];  % Left boundary
    Iout(120:480, 530:540, :) = [50 50 50];  % Right boundary

    % Add some lane markings (faded, typical of Indian roads)
    Iout(200:210, 300:340, :) = [200 200 200];  % Faded center line
    Iout(300:310, 200:260, :) = [200 200 200];  % Faded lane line

    % Add some objects for context
    % Vehicle-like rectangles
    Iout(250:300, 200:280, :) = [0 0 200];  % Blue car
    Iout(350:400, 400:480, :) = [200 0 0];   % Red truck

    % Add a person
    Iout(150:200, 500:520, :) = [255 200 200];  % Person (light pink)
end

function confidence = computeBoundaryConfidence(boundaryData, edgeImage, smoothedCoeffs)
    % Compute confidence score for boundary detection
    if isempty(boundaryData) || size(boundaryData, 1) < 2
        confidence = 0;
        return;
    end

    % Factor 1: Length of boundary (longer = more confident)
    boundaryLength = sum(sqrt(sum(diff(boundaryData(:, [1 3])').^2 + diff(boundaryData(:, [2 4])').^2, 1)));
    lengthFactor = min(boundaryLength / 200, 1);  % Normalize by expected length

    % Factor 2: Edge strength along boundary
    edgeStrength = 0;
    if ~isempty(boundaryData)
        for i = 1:size(boundaryData, 1)
            % Sample points along the line segment
            xPts = linspace(boundaryData(i,1), boundaryData(i,3), 10);
            yPts = linspace(boundaryData(i,2), boundaryData(i,4), 10);
            for j = 1:numel(xPts)
                x = round(xPts(j));
                y = round(yPts(j));
                if x >= 1 && x <= size(edgeImage,2) && y >= 1 && y <= size(edgeImage,1)
                    edgeStrength = edgeStrength + double(edgeImage(y,x));
                end
            end
        end
        edgeStrength = edgeStrength / (size(boundaryData, 1) * 10);
        edgeStrengthFactor = min(edgeStrength / 50, 1);  % Normalize
    else
        edgeStrengthFactor = 0;
    end

    % Factor 3: Consistency with smoothed model
    modelConsistency = 1;  % Placeholder - would compute deviation from model

    % Factor 4: Temporal stability (would use history in real implementation)
    temporalStability = 0.8;  // Placeholder

    % Weighted combination
    confidence = 0.3 * lengthFactor + 0.3 * edgeStrengthFactor + 0.2 * modelConsistency + 0.2 * temporalStability;
    confidence = min(max(confidence, 0), 1);  % Clamp to [0,1]
end

% Helper function to extract vertices from houghlines output
function points = vertix(pointsCell)
    if isempty(pointsCell)
        points = zeros(0,2);
        return;
    end
    points = [pointsCell{:}];
end