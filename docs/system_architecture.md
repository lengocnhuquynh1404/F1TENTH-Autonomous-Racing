# System Architecture

## Autonomy workflow

1. **Simulation and sensing:** obtain the vehicle sensor data and simulator state.
2. **Mapping:** create or load an occupancy-grid map.
3. **Global planning:** compute a route through the mapped track.
4. **Path smoothing:** convert the route into a continuous trajectory suitable for tracking.
5. **Control:** calculate steering and speed commands to follow the trajectory.
6. **Evaluation:** measure laps, detect invalid runs, preserve logs, and record ROS 2 data.

## Data interfaces

Document the actual topic names, message types, coordinate frames, and CSV schema used by the current implementation here. Verify them with the running ROS 2 graph before treating this document as final.

| Stage | Input | Output | Current implementation |
|---|---|---|---|
| Mapping | Sensor observations | Occupancy map | To be documented |
| Planning | Map, start and goal | Global route | To be documented |
| Smoothing | Planned waypoints | Smoothed trajectory CSV | To be documented |
| Control | Vehicle state, trajectory | Drive command | To be documented |
| Evaluation | Lap events and telemetry | Lap-time records | To be documented |

## Coordinate frames

Record the map, vehicle, and sensor frame names and their TF relationships after validating them in the target launch configuration.
