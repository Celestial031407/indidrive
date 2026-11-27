# MATLAB Environment Setup Guide for Indian Road Autonomous Driving Project

## Required MATLAB Toolboxes
To implement this autonomous driving system for Indian road conditions, you need to install the following MATLAB toolboxes:

1. **Automated Driving Toolbox** - Core toolbox for autonomous driving applications
   - Provides sensor models (camera, LiDAR, radar)
   - Includes scenario datasets and baseline algorithms
   - Offers functions for object detection, tracking, and sensor fusion

2. **RoadRunner** - For scene design and scenario creation
   - Used to create detailed Indian road environments
   - Enables creation of custom scenarios for testing

3. **Navigation Toolbox** - For path planning and navigation algorithms

4. **Stateflow** - For designing decision logic and state machines

5. **Vehicle Dynamics Blockset** - For vehicle modeling and dynamics simulation

6. **Deep Learning Toolbox** - For implementing neural networks for detection and prediction

7. **Computer Vision Toolbox** - For image processing and camera-based perception

8. **Lidar Toolbox** - For LiDAR data processing and point cloud analysis

9. **Radar Toolbox** - For radar signal processing and object detection

## Installation Instructions
1. Open MATLAB
2. Go to Home tab → Add-Ons → Get Add-Ons
3. Search for each toolbox by name and install
4. Alternatively, use the MATLAB Add-On Explorer to install all required toolboxes at once

## Verification
After installation, verify that each toolbox is properly installed by running:
```matlab
ver % Displays version information for all installed toolboxes
```

You should see all the above-listed toolboxes in the output.

## Project Directory Structure
The project follows this directory structure:
```
IndianRoadAutonomousDriving/
├── data/
│   ├── idd_dataset/                 % Indian Driving Dataset
│   ├── roadrunner_scenes/           % Custom RoadRunner scenes
│   ├── synthetic_scenarios/         % Team-created synthetic scenarios
│   └── mathworks_datasets/          % MathWorks built-in datasets
├── models/
│   ├── perception/                  % Perception system models
│   ├── prediction/                  % Prediction system models
│   ├── planning/                    % Planning system models
│   └── vehicle_dynamics/            % Vehicle dynamics models
├── scenarios/                       % Scenario configuration files
├── scripts/                         % MATLAB scripts
└── results/                         % Simulation results and outputs
```

## Next Steps
After setting up the environment:
1. Download and prepare the Indian Driving Dataset (IDD) from https://idd.insaan.iiit.ac.in
2. Begin implementing the perception system components
3. Start creating RoadRunner scenes for Indian road environments

## Notes
- Ensure you have a compatible MATLAB version (R2023a or later recommended)
- Some toolboxes may require additional licenses
- For deep learning components, a GPU is recommended for training
- The project assumes familiarity with MATLAB/Simulink basics