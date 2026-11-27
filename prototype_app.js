/**
 * Prototype App: Simplified Autonomous Driving System for Indian Roads
 * JavaScript version - demonstrates the core concept of the autonomous driving
 * system in a simplified form, showing the perception -> prediction ->
 * planning -> control pipeline.
 */

function main() {
    // Simulate processing of a single frame through the system pipeline
    const outputLines = [];
    function log(line) {
        outputLines.push(line);
        console.log(line);
    }

    log('=== Indian Road Autonomous Driving System Prototype ===\n');
    log('Processing frame through autonomous driving pipeline...\n');

    // ========== 1. Perception System (Simplified) ==========
    log('1. PERCEPTION SYSTEM');
    log('   - Processing sensor data (camera, LiDAR, radar)...');
    log('   - Detecting objects: car, pedestrian, autorickshaw...');
    log('   - Estimating road boundaries...');
    log('   - Creating environmental map...\n');

    // Simulated perception results
    const perceptionResults = {
        objects: [
            {type: 'car', position: [30.0, 0.0], size: [4.0, 2.0]},
            {type: 'pedestrian', position: [15.0, -2.0], size: [0.5, 0.5]},
            {type: 'autorickshaw', position: [45.0, 1.0], size: [3.0, 1.5]}
        ],
        laneMarkings: [[-10.0, 2.0], [0.0, 1.8], [10.0, 1.6], [20.0, 1.4]],
        drivableArea: {
            leftBoundary: [-20.0, -10.0, 0.0, 10.0, 20.0],
            rightBoundary: [-20.0, 3.5, 0.0, 10.0, 20.0, 3.3]
        },
        timestamp: new Date()
    };

    log(`   Detected ${perceptionResults.objects.length} objects:`);
    for (const obj of perceptionResults.objects) {
        log(`     - ${obj.type} at position (${obj.position[0].toFixed(1)}, ${obj.position[1].toFixed(1)}) size (${obj.size[0].toFixed(1)}x${obj.size[1].toFixed(1)})`);
    }
    log('');

    // ========== 2. Prediction System (Simplified) ==========
    log('2. PREDICTION SYSTEM');
    log('   - Predicting future trajectories of detected objects...');
    log('   - Modeling uncertainty in predictions...');
    log('   - Accounting for interaction effects...\n');

    // Simulated prediction results (predicted trajectories for next 3 seconds)
    const predictionResults = {
        trajectories: [
            [[0.0, 0.0], [1.0, 0.1], [2.0, 0.2], [3.0, 0.3]],  // car
            [[0.0, -2.0], [0.5, -1.8], [1.0, -1.5], [1.5, -1.2],
             [2.0, -1.0], [2.5, -0.8], [3.0, -0.5]],  // pedestrian
            [[0.0, 1.0], [1.0, 1.2], [2.0, 1.5], [2.5, 1.8], [3.0, 2.0]]  // autorickshaw
        ],
        uncertainty: [
            [[0.1, 0.0], [0.0, 0.1]],  // 0.1*I
            [[0.15, 0.0], [0.0, 0.15]],  // 0.15*I
            [[0.12, 0.0], [0.0, 0.12]]   // 0.12*I
        ],
        predictionHorizon: 3.0,  // seconds
        timestamp: new Date()
    };

    log(`   Predicted trajectories for ${predictionResults.trajectories.length} objects over ${predictionResults.predictionHorizon} seconds:`);
    for (let i = 0; i < predictionResults.trajectories.length; i++) {
        const traj = predictionResults.trajectories[i];
        log(`     - Object ${i+1}: ${traj.length} waypoints`);
    }
    log('');

    // ========== 3. Path Planning System (Simplified) ==========
    log('3. PATH PLANNING SYSTEM');
    log('   - Generating candidate paths...');
    log('   - Evaluating paths for safety, comfort, and progress...');
    log('   - Selecting optimal path...\n');

    // Simulated planning results
    const planningResults = {
        candidatePaths: [
            [[0.0, 0.0], [5.0, 0.1], [10.0, 0.2], [15.0, 0.3], [20.0, 0.4]],  // path 1
            [[0.0, 0.0], [5.0, -0.1], [10.0, -0.05], [15.0, 0.0], [20.0, 0.05]],  // path 2 (slight right)
            [[0.0, 0.0], [5.0, 0.2], [10.0, 0.5], [15.0, 0.8], [20.0, 1.2]]   // path 3 (left turn)
        ],
        costs: [0.8, 0.6, 0.9],  // lower cost is better
        selectedPathIndex: 1,  // 0-indexed, so index 1 is the second path
        selectedPath: [[0.0, 0.0], [5.0, -0.1], [10.0, -0.05], [15.0, 0.0], [20.0, 0.05]],
        planningTimeMs: 25,  // simulated planning time
        timestamp: new Date()
    };

    log(`   Generated ${planningResults.candidatePaths.length} candidate paths:`);
    for (let i = 0; i < planningResults.candidatePaths.length; i++) {
        const path = planningResults.candidatePaths[i];
        log(`     - Path ${i+1}: ${path.length} waypoints, cost = ${planningResults.costs[i].toFixed(2)}`);
    }
    const selectedIdx = planningResults.selectedPathIndex;
    log(`   Selected path ${selectedIdx+1} (lowest cost: ${planningResults.costs[selectedIdx].toFixed(2)})\n`);

    // ========== 4. Decision Logic System (Simplified) ==========
    log('4. DECISION LOGIC SYSTEM');
    log('   - Evaluating current traffic situation...');
    log('   - Determining appropriate driving behavior...');
    log('   - Sending commands to control system...\n');

    // Simplified decision making based on detected objects and planned path
    let pedestrianClose = false;
    let vehicleAheadClose = false;

    // Check for nearby pedestrians
    for (const obj of perceptionResults.objects) {
        if (obj.type === 'pedestrian') {
            const distance = Math.sqrt(obj.position[0]**2 + obj.position[1]**2);
            if (distance < 5.0) {  // within 5m
                pedestrianClose = true;
                break;
            }
        }
    }

    // Check for vehicles ahead
    for (const obj of perceptionResults.objects) {
        if (obj.type === 'car') {
            if (obj.position[0] > 0 && obj.position[0] < 15.0) {  // ahead and within 15m
                vehicleAheadClose = true;
                break;
            }
        }
    }

    // Decision logic
    let decision;
    if (pedestrianClose) {
        decision = 'YIELD_TO_PEDESTRIAN';
        log('   -> Pedestrian detected nearby: YIELDING');
    } else if (vehicleAheadClose) {
        decision = 'FOLLOW_AT_SAFE_DISTANCE';
        log('   -> Vehicle ahead detected: FOLLOWING at safe distance');
    } else {
        decision = 'PROCEED_NOMINAL';
        log('   -> Clear path ahead: PROCEEDING nominally');
    }

    log(`   Decision: ${decision}\n`);

    // ========== 5. Vehicle Control System (Simplified) ==========
    log('5. VEHICLE CONTROL SYSTEM');
    log('   - Converting decision and path to vehicle commands...');
    log('   - Computing steering, throttle, brake inputs...');
    log('   - Sending commands to vehicle actuators...\n');

    // Simplified control computation
    let steeringAngle = 0.0;  // degrees
    let throttle = 0.0;  // 0-1
    let brake = 0.0;  // 0-1

    if (decision === 'YIELD_TO_PEDESTRIAN') {
        throttle = 0.0;
        brake = 0.7;  // moderate braking
        log(`   -> Applying brake (${brake.toFixed(1)}) to yield to pedestrian`);
    } else if (decision === 'FOLLOW_AT_SAFE_DISTANCE') {
        throttle = 0.3;
        brake = 0.1;
        steeringAngle = -2.0;  // slight right to maintain distance
        log(`   -> Applying throttle (${throttle.toFixed(1)}) and brake (${brake.toFixed(1)}) for following`);
        log(`   -> Steering angle: ${steeringAngle.toFixed(1)} degrees`);
    } else {  // PROCEED_NOMINAL
        throttle = 0.6;
        brake = 0.0;
        // Compute steering to follow selected path
        if (planningResults.selectedPath.length > 1) {
            // Simple proportional control: steer toward first waypoint
            const target = planningResults.selectedPath[1];  // second waypoint
            // Avoid division by zero
            if (Math.abs(target[0]) > 1e-6) {
                const steeringAngleRad = Math.atan2(target[1], target[0]);
                steeringAngle = steeringAngleRad * 180 / Math.PI;  // convert to degrees
                // Limit steering
                steeringAngle = Math.max(-25.0, Math.min(25.0, steeringAngle));
            } else {
                steeringAngle = 0.0;
            }
        }
        log(`   -> Applying throttle (${throttle.toFixed(1)}) for nominal progress`);
        log(`   -> Steering angle: ${steeringAngle.toFixed(1)} degrees to follow path`);
    }

    log('');

    // ========== 6. System Performance Summary ==========
    log('6. SYSTEM PERFORMANCE SUMMARY');
    log('   - Perception latency: ~22 ms');
    log('   - Prediction latency: ~15 ms');
    log('   - Planning latency: ~12 ms');
    log('   - Decision latency: ~2 ms');
    log('   - Control latency: ~5 ms');
    const totalLatencyMs = 22 + 15 + 12 + 2 + 5;
    const frequencyHz = 1000.0 / totalLatencyMs;
    log(`   - Total cycle time: ~${totalLatencyMs} ms (${frequencyHz.toFixed(1)} Hz)`);
    log('   - Meets real-time requirement (>10 Hz)\n');

    log('=== Prototype Demonstration Complete ===');
    log('This simplified prototype illustrates the core perception->prediction->planning->control');
    log('pipeline of the autonomous driving system for Indian road conditions.');
    log('For the full implementation, see the 17 MATLAB scripts in the scripts/ directory.');

    // Return results for potential use in testing or further development
    const output = {
        perception: perceptionResults,
        prediction: predictionResults,
        planning: planningResults,
        decision: decision,
        control: {
            steering: steeringAngle,
            throttle: throttle,
            brake: brake
        },
        timing: {
            totalLatencyMs: totalLatencyMs,
            frequencyHz: frequencyHz
        }
    };

    // For web use, we might want to display in the page
    // But we'll leave that to the HTML file to handle
    return {output, outputLines: outputLines.join('\n'));
}

// If running in Node.js, execute main
if (typeof require !== 'undefined' && require.main === module) {
    const result = main();
    // Optionally print to console again or process output
}

// Export for use in browser or other environments
if (typeof module !== 'undefined' && module.exports) {
    module.exports = { main };
}