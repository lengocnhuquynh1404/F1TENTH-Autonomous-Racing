# F1TENTH Autonomous Racing

An autonomous racing project for the F1TENTH platform using ROS 2 and the AutoDRIVE simulator. The repository is organized around the complete autonomy pipeline: mapping, global path planning, path smoothing, vehicle control, and experimental evaluation.

> **Project status:** Work in progress. Experimental results, videos, and rosbag recordings will be added only after they have been generated and verified.

## Project Pipeline

```text
Simulator / Sensors
       |
       v
   Mapping
       |
       v
 Global Path Planning
       |
       v
  Path Smoothing
       |
       v
 Vehicle Controller
       |
       v
 Autonomous Vehicle
       |
       v
 Lap Evaluation + ROS 2 Rosbag
```

## Repository Structure

| Directory | Purpose |
|---|---|
| `mapping/` | Map files, mapping configuration, and launch instructions |
| `path_planning/` | Global planner implementation and configuration |
| `path_smoothing/` | Waypoint processing and smoothed trajectory files |
| `control/` | Vehicle controller, launch files, and parameters |
| `rosbag/` | Instructions and metadata for recorded ROS 2 data |
| `results/` | Lap-time records and evaluation evidence |
| `videos/` | Demonstration video links |
| `docs/` | Installation, architecture, and testing documentation |

## Main Components

### 1. Mapping
Build or load an occupancy-grid map for the selected racing environment. Map assets and configuration belong in [mapping/](mapping/).

### 2. Global Path Planning
Generate a collision-aware global route on the map. The planning implementation, configuration, and generated route should be documented in [path_planning/](path_planning/).

### 3. Path Smoothing
Convert the planned route into a continuous, drivable trajectory. Store waypoint inputs, processing scripts, and exported CSV files in [path_smoothing/](path_smoothing/).

### 4. Vehicle Control
Track the smoothed trajectory using the selected steering and speed-control methods. Controller source code, parameters, and launch instructions belong in [control/](control/).

### 5. Experimental Evaluation
The project evaluation is organized around the requirements below. Results remain **Pending** until supported by logs or recordings.

## Evaluation Checklist

| Evaluation item | Requirement | Evidence | Status |
|---|---|---|---|
| Test 1 | Complete 10 consecutive laps without wall collision | Lap counter, simulator video, controller logs | Pending |
| Test 2 | Record the fastest valid lap from the 10-lap run | Lap-time log and video | Pending |
| ROS 2 rosbag | Provide a rosbag recording of the run | Bag directory or downloadable archive, topic list | Pending |
| Mapping | Demonstrate map generation or map loading | Map image, configuration, RViz evidence | In progress |
| Path Planning | Demonstrate global route generation | Planner source, route visualization | In progress |
| Path Smoothing | Demonstrate a smoothed trajectory | Script, input/output waypoint files, plot | In progress |
| Control | Demonstrate trajectory tracking and lap measurement | Controller source, logs, video | In progress |

### Lap-time record

Update `results/lap_times.csv` with measured values. Do not enter estimated or fabricated times.

| Run | Lap 1 | Lap 2 | Lap 3 | Lap 4 | Lap 5 | Lap 6 | Lap 7 | Lap 8 | Lap 9 | Lap 10 | Fastest lap |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Test run 1 | — | — | — | — | — | — | — | — | — | — | — |

## Demonstration Videos

Add links to publicly accessible videos in [videos/README.md](videos/README.md). Recommended evidence:

- Mapping and map visualization.
- Global path planning.
- Path smoothing result.
- Individual lap-time demonstration.
- Complete 10-lap Test 1 run.
- Test 2 fastest valid lap.

## Software Environment

The intended development environment is:

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- RViz2
- AutoDRIVE / F1TENTH simulation environment

Exact package dependencies and setup commands will be maintained in [docs/installation.md](docs/installation.md).

## Reproducibility

For each experiment, record:

1. Map and track configuration.
2. Git commit or source-code version.
3. Controller and planner parameters.
4. Simulator settings.
5. ROS 2 topics recorded.
6. Lap times and collision status.
7. Video and rosbag references.

## Repository Rubric

The supplied rubric lists four repository components worth 10 points each (Mapping, Path Planning, Path Smoothing, and Control), plus Test 1 (10), Test 2 (10), and Rosbag (10), for **70 points across the listed items**. Any additional points should be added only when the official rubric is available.

## Acknowledgements

This project is developed for the F1TENTH / AutoDRIVE autonomous racing workflow. External repositories and documentation may be used as technical references; implementation details and experimental results in this repository should reflect this project's own work.
