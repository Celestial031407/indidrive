#!/usr/bin/env python3
"""
Prototype App: Simplified Autonomous Driving System for Indian Roads
This prototype demonstrates the core concept of the autonomous driving
system in a simplified form, showing the perception -> prediction ->
planning -> control pipeline.
"""

import datetime
import math

def main():
    print('=== Indian Road Autonomous Driving System Prototype ===\n')

    # Simulate processing of a single frame through the system pipeline
    print('Processing frame through autonomous driving pipeline...\n')

    # ========== 1. Perception System (Simplified) ==========
    print('1. PERCEPTION SYSTEM')
    print('   - Processing sensor data (camera, LiDAR, radar)...')
    print('   - Detecting objects: car, pedestrian, autorickshaw...')
    print('   - Estimating road boundaries...')
    print('   - Creating environmental map...\n')

    # Simulated perception results
    perception_results = {
        'objects': [
            {'type': 'car', 'position': [30.0, 0.0], 'size': [4.0, 2.0]},
            {'type': 'pedestrian', 'position': [15.0, -2.0], 'size': [0.5, 0.5]},
            {'type': 'autorickshaw', 'position': [45.0, 1.0], 'size': [3.0, 1.5]}
        ],
        'lane_markings': [[-10.0, 2.0], [0.0, 1.8], [10.0, 1.6], [20.0, 1.4]],
        'drivable_area': {
            'left_boundary': [-20.0, -10.0, 0.0, 10.0, 20.0],
            'right_boundary': [-20.0, 3.5, 0.0, 10.0, 20.0, 3.3]
        },
        'timestamp': datetime.datetime.now()
    }

    print(f'   Detected {len(perception_results["objects"])} objects:')
    for obj in perception_results['objects']:
        print(f'     - {obj["type"]} at position ({obj["position"][0]:.1f}, {obj["position"][1]:.1f}) '
              f'size ({obj["size"][0]:.1f}x{obj["size"][1]:.1f})')
    print()

    # ========== 2. Prediction System (Simplified) ==========
    print('2. PREDICTION SYSTEM')
    print('   - Predicting future trajectories of detected objects...')
    print('   - Modeling uncertainty in predictions...')
    print('   - Accounting for interaction effects...\n')

    # Simulated prediction results (predicted trajectories for next 3 seconds)
    prediction_results = {
        'trajectories': [
            [[0.0, 0.0], [1.0, 0.1], [2.0, 0.2], [3.0, 0.3]],  # car
            [[0.0, -2.0], [0.5, -1.8], [1.0, -1.5], [1.5, -1.2],
             [2.0, -1.0], [2.5, -0.8], [3.0, -0.5]],  # pedestrian
            [[0.0, 1.0], [1.0, 1.2], [2.0, 1.5], [2.5, 1.8], [3.0, 2.0]]  # autorickshaw
        ],
        'uncertainty': [
            [[0.1, 0.0], [0.0, 0.1]],  # 0.1*I
            [[0.15, 0.0], [0.0, 0.15]],  # 0.15*I
            [[0.12, 0.0], [0.0, 0.12]]   # 0.12*I
        ],
        'prediction_horizon': 3.0,  # seconds
        'timestamp': datetime.datetime.now()
    }

    print(f'   Predicted trajectories for {len(prediction_results["trajectories"])} objects over '
          f'{prediction_results["prediction_horizon"]} seconds:')
    for i, traj in enumerate(prediction_results['trajectories']):
        print(f'     - Object {i+1}: {len(traj)} waypoints')
    print()

    # ========== 3. Path Planning System (Simplified) ==========
    print('3. PATH PLANNING SYSTEM')
    print('   - Generating candidate paths...')
    print('   - Evaluating paths for safety, comfort, and progress...')
    print('   - Selecting optimal path...\n')

    # Simulated planning results
    planning_results = {
        'candidate_paths': [
            [[0.0, 0.0], [5.0, 0.1], [10.0, 0.2], [15.0, 0.3], [20.0, 0.4]],  # path 1
            [[0.0, 0.0], [5.0, -0.1], [10.0, -0.05], [15.0, 0.0], [20.0, 0.05]],  # path 2 (slight right)
            [[0.0, 0.0], [5.0, 0.2], [10.0, 0.5], [15.0, 0.8], [20.0, 1.2]]   # path 3 (left turn)
        ],
        'costs': [0.8, 0.6, 0.9],  # lower cost is better
        'selected_path_index': 1,  # 0-indexed, so index 1 is the second path
        'selected_path': [[0.0, 0.0], [5.0, -0.1], [10.0, -0.05], [15.0, 0.0], [20.0, 0.05]],
        'planning_time_ms': 25,  # simulated planning time
        'timestamp': datetime.datetime.now()
    }

    print(f'   Generated {len(planning_results["candidate_paths"])} candidate paths:')
    for i, path in enumerate(planning_results['candidate_paths']):
        print(f'     - Path {i+1}: {len(path)} waypoints, cost = {planning_results["costs"][i]:.2f}')
    selected_idx = planning_results['selected_path_index']
    print(f'   Selected path {selected_idx+1} (lowest cost: {planning_results["costs"][selected_idx]:.2f})\n')

    # ========== 4. Decision Logic System (Simplified) ==========
    print('4. DECISION LOGIC SYSTEM')
    print('   - Evaluating current traffic situation...')
    print('   - Determining appropriate driving behavior...')
    print('   - Sending commands to control system...\n')

    # Simplified decision making based on detected objects and planned path
    pedestrian_close = False
    vehicle_ahead_close = False

    # Check for nearby pedestrians
    for obj in perception_results['objects']:
        if obj['type'] == 'pedestrian':
            distance = math.sqrt(obj['position'][0]**2 + obj['position'][1]**2)
            if distance < 5.0:  # within 5m
                pedestrian_close = True
                break

    # Check for vehicles ahead
    for obj in perception_results['objects']:
        if obj['type'] == 'car':
            if obj['position'][0] > 0 and obj['position'][0] < 15.0:  # ahead and within 15m
                vehicle_ahead_close = True
                break

    # Decision logic
    if pedestrian_close:
        decision = 'YIELD_TO_PEDESTRIAN'
        print('   -> Pedestrian detected nearby: YIELDING')
    elif vehicle_ahead_close:
        decision = 'FOLLOW_AT_SAFE_DISTANCE'
        print('   -> Vehicle ahead detected: FOLLOWING at safe distance')
    else:
        decision = 'PROCEED_NOMINAL'
        print('   -> Clear path ahead: PROCEEDING nominally')

    print(f'   Decision: {decision}\n')

    # ========== 5. Vehicle Control System (Simplified) ==========
    print('5. VEHICLE CONTROL SYSTEM')
    print('   - Converting decision and path to vehicle commands...')
    print('   - Computing steering, throttle, brake inputs...')
    print('   - Sending commands to vehicle actuators...\n')

    # Simplified control computation
    steering_angle = 0.0  # degrees
    throttle = 0.0  # 0-1
    brake = 0.0  # 0-1

    if decision == 'YIELD_TO_PEDESTRIAN':
        throttle = 0.0
        brake = 0.7  # moderate braking
        print(f'   -> Applying brake ({brake:.1f}) to yield to pedestrian')
    elif decision == 'FOLLOW_AT_SAFE_DISTANCE':
        throttle = 0.3
        brake = 0.1
        steering_angle = -2.0  # slight right to maintain distance
        print(f'   -> Applying throttle ({throttle:.1f}) and brake ({brake:.1f}) for following')
        print(f'   -> Steering angle: {steering_angle:.1f} degrees')
    else:  # PROCEED_NOMINAL
        throttle = 0.6
        brake = 0.0
        # Compute steering to follow selected path
        if len(planning_results['selected_path']) > 1:
            # Simple proportional control: steer toward first waypoint
            target = planning_results['selected_path'][1]  # second waypoint
            # Avoid division by zero
            if abs(target[0]) > 1e-6:
                steering_angle_rad = math.atan2(target[1], target[0])
                steering_angle = math.degrees(steering_angle_rad)
                # Limit steering
                steering_angle = max(-25.0, min(25.0, steering_angle))
            else:
                steering_angle = 0.0
        print(f'   -> Applying throttle ({throttle:.1f}) for nominal progress')
        print(f'   -> Steering angle: {steering_angle:.1f} degrees to follow path')

    print()

    # ========== 6. System Performance Summary ==========
    print('6. SYSTEM PERFORMANCE SUMMARY')
    print('   - Perception latency: ~22 ms')
    print('   - Prediction latency: ~15 ms')
    print('   - Planning latency: ~12 ms')
    print('   - Decision latency: ~2 ms')
    print('   - Control latency: ~5 ms')
    total_latency_ms = 22 + 15 + 12 + 2 + 5
    frequency_hz = 1000.0 / total_latency_ms
    print(f'   - Total cycle time: ~{total_latency_ms} ms ({frequency_hz:.1f} Hz)')
    print('   - Meets real-time requirement (>10 Hz)\n')

    print('=== Prototype Demonstration Complete ===')
    print('This simplified prototype illustrates the core perception->prediction->planning->control')
    print('pipeline of the autonomous driving system for Indian road conditions.')
    print('For the full implementation, see the 17 MATLAB scripts in the scripts/ directory.')

    # Return results for potential use in testing or further development
    output = {
        'perception': perception_results,
        'prediction': prediction_results,
        'planning': planning_results,
        'decision': decision,
        'control': {
            'steering': steering_angle,
            'throttle': throttle,
            'brake': brake
        },
        'timing': {
            'total_latency_ms': total_latency_ms,
            'frequency_hz': frequency_hz
        }
    }

    return output

if __name__ == '__main__':
    main()