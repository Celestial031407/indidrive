# Indian Driving Dataset (IDD) Preparation Guide

## Overview
The Indian Driving Dataset (IDD) is a comprehensive dataset for autonomous driving research in Indian road conditions. It contains diverse traffic scenes with detailed annotations for various road users commonly found in India.

## Dataset Access
- **URL**: https://idd.insaan.iiit.ac.in
- **Access Procedure**:
  1. Visit the IDD website
  2. Register for access to the dataset
  3. Follow the instructions to download the dataset
  4. Note: The dataset may have usage restrictions - please review and comply with the license terms

## Dataset Contents
IDD typically includes:
- **Images**: High-resolution driving scene images
- **Annotations**: Detailed pixel-level and bounding box annotations for:
  * Vehicles (cars, buses, trucks, auto-rickshaws)
  * Vulnerable road users (pedestrians, bicyclists)
  * Animals (cows, dogs, etc.)
  * Infrastructure (traffic lights, signs)
  * Road lanes and boundaries
- **Sequences**: Video sequences for temporal analysis
- **Metadata**: Information about recording conditions, locations, etc.

## Preparation Steps

### 1. Download the Dataset
After obtaining access:
```bash
# Example download command (actual method may vary)
wget [dataset_download_url]
# or use the provided download mechanism from the IDD website
```

### 2. Organize the Dataset Structure
Place the downloaded dataset in:
```
IndianRoadAutonomousDriving/data/idd_dataset/
```

Recommended internal structure:
```
idd_dataset/
├── leftImg8bit/           % Camera images (if following cityscapes format)
├── rightImg8bit/          % Stereo images (if available)
├── gtFine/                % Ground truth annotations
│   ├── train/
│   ├── val/
│   └── test/
├── video_sequences/       % Video files if provided
└── metadata/              % Dataset metadata files
```

### 3. Convert to MATLAB-Friendly Format
Create MATLAB-compatible data structures:

#### Option A: Using imageDatastore and pixelLabelDatastore
```matlab
% Example code for setting up datastores
imds = imageDatastore('path/to/idd_dataset/leftImg8bit');
pxds = pixelLabelDatastore('path/to/idd_dataset/gtFine', classNames, pixelLabelIDs);
```

#### Option B: Creating groundTruth Objects
```matlab
% Load image filenames and annotation data
imgDir = fullfile('data', 'idd_dataset', 'leftImg8bit');
labelDir = fullfile('data', 'idd_dataset', 'gtFine');

% Create groundTruth object
gTruth = groundTruth(dataSource, labelDefinitions);
```

### 4. Define Class Labels for Indian Road Users
IDD includes classes specific to Indian roads. Define these in MATLAB:

```matlab
% Define class labels and corresponding label IDs
classNames = ["background" ...
              "car" ...
              "truck" ...
              "bus" ...
              "autorickshaw" ...
              "bicycle" ...
              "person" ...
              "rider" ...
              "animal" ...
              "traffic light" ...
              "traffic sign" ...
              "vehicle fallback" ...
              "curb" ...
              "wall" ...
              "fence" ...
              "guard rail" ...
              "billboard" ...
              "speed bump" ...
              "road"];  % Add other relevant classes

pixelLabelIDs = [0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19]';

% Create label definitions table
labelDefinitions = table(classNames', pixelLabelIDs', ...
    'VariableNames', {'Name', 'PixelLabelID'});
```

### 5. Preprocess Images for Training
Common preprocessing steps:
- Resize images to network input dimensions
- Normalize pixel values
- Data augmentation (rotation, scaling, flipping)
- Handling class imbalance

Example preprocessing pipeline:
```matlab
% Initialize image augmenter
augmenter = imageDataAugmenter('RandRotation', [-10 10], ...
    'RandXTranslation', [-10 10], ...
    'RandYTranslation', [-10 10], ...
    'RandScale', [0.9 1.1]);

% Create augmented image datastore
augimds = augmentedImageDatastore([inputSize inputSize], imds, ...
    'DataAugmentation', augmenter, 'OutputSizeMode', 'randcrop');
```

### 6. Validate Dataset Integration
Test that MATLAB can correctly read and process the dataset:
```matlab
% Read a sample image and label
I = readimage(imds, 1);
L = read(pxds, 1);

% Display results
figure;
subplot(1,2,1);
imshow(I);
title('Input Image');

subplot(1,2,2);
labeloverlay = labeloverlay(I, L);
imshow(labeloverlay);
title('Ground Truth Overlay');
```

## Integration with MATLAB Automated Driving Tools
Once prepared, the IDD can be used with:
- **Object Detectors**: trainYOLOv2ObjectDetector, trainFasterRCNNObjectDetector
- **Object Trackers**: vision.PointTracker, vision.KalmanFilter
- **Sensor Fusion**: Joint probabilistic data association trackers
- **Scenario Processing**: drivingScenario, actor, vehicle models

## Tips for Working with IDD
1. **Storage**: IDD can be large - ensure sufficient disk space
2. **Processing**: Consider using MATLAB's tall arrays or parallel processing for large datasets
3. **Annotation Quality**: Verify annotation quality for your specific use case
4. **Class Imbalance**: Some classes (like animals) may be underrepresented - consider sampling strategies
5. **Temporal Consistency**: For video sequences, ensure temporal alignment of annotations

## References
- IDD Website: https://idd.insaan.iiit.ac.in
- IDD Research Papers: Check the website for associated publications
- MATLAB Automated Driving Toolbox Documentation: https://www.mathworks.com/help/driving/

## Troubleshooting
- **Download Issues**: Contact IDD administrators for access problems
- **Format Issues**: Ensure annotation formats are compatible with MATLAB's expected formats
- **Memory Issues**: Use batch processing or reduce image resolution for initial experiments
- **Class Definition Mismatches**: Verify that IDD class names match your defined classNames array