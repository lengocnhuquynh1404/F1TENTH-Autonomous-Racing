# F1TENTH Autonomous Racing

**An end-to-end autonomous racing project built with ROS 2 and the AutoDRIVE simulator.**

This repository documents the development of an autonomous F1TENTH-style racing vehicle, from track representation and global route generation to trajectory smoothing, vehicle control, and lap-time evaluation.

The objective is to build a reproducible autonomy pipeline and evaluate it using two driving challenges: completing ten consecutive laps without a wall collision, and identifying the fastest valid lap in a ten-lap run.

> **Development status:** Work in progress. The repository structure and documentation are being prepared alongside the implementation. Performance claims, lap times, and completion statuses will be updated only when supported by actual simulator runs, logs, and recordings.

---

## Table of Contents

- [Project Overview](#project-overview)
- [Objectives](#objectives)
- [System Architecture](#system-architecture)
- [Autonomy Pipeline](#autonomy-pipeline)
  - [1. Mapping](#1-mapping)
  - [2. Global Path Planning](#2-global-path-planning)
  - [3. Path Smoothing](#3-path-smoothing)
  - [4. Vehicle Control](#4-vehicle-control)
  - [5. Lap Counting and Timing](#5-lap-counting-and-timing)
- [Repository Structure](#repository-structure)
- [Development Environment](#development-environment)
- [Build and Run Workflow](#build-and-run-workflow)
- [Evaluation and Results](#evaluation-and-results)
- [ROS 2 Data Recording](#ros-2-data-recording)
- [Demonstration Videos](#demonstration-videos)
- [Reproducibility](#reproducibility)
- [Current Development Status](#current-development-status)
- [References](#references)

## Project Overview

Autonomous racing requires several subsystems to work together reliably. A vehicle must understand the track, calculate a feasible route, follow that route smoothly, and maintain a suitable speed while responding to the geometry of the circuit.

This project separates those responsibilities into modular stages:

1. **Mapping** — provide a representation of the racing environment.
2. **Global path planning** — calculate a route through the mapped track.
3. **Path smoothing** — produce a continuous trajectory from the planned waypoints.
4. **Vehicle control** — follow the trajectory through steering and speed commands.
5. **Evaluation** — measure lap completion, lap time, collisions, and runtime behavior.

The implementation is developed in ROS 2 and tested in the AutoDRIVE simulation environment. RViz2 is used where appropriate to inspect maps, paths, and coordinate frames.

## Objectives

The project is organized around the following goals:

- Develop a modular ROS 2 autonomous-driving pipeline.
- Generate a usable global route from a track map.
- Smooth the planned route into a trajectory suitable for a racing vehicle.
- Implement trajectory tracking and speed regulation.
- Count completed laps and measure lap times automatically.
- Validate driving performance through repeatable simulator experiments.
- Preserve experiment evidence, including logs, videos, CSV results, and ROS 2 bag recordings.

## System Architecture

The high-level data flow is:

```text
             AutoDRIVE Simulator
                      |
               Vehicle / Sensors
                      |
                      v
                  Mapping
                      |
                 Occupancy Map
                      |
                      v
              Global Path Planner
                      |
                Planned Waypoints
                      |
                      v
                Path Smoothing
                      |
              Smoothed Path (CSV)
                      |
                      v
               Vehicle Controller
                /             \
       Steering command    Speed command
                \             /
                      |
                      v
                Vehicle Motion
                      |
                      v
           Lap Counter / Lap Timer
                      |
                      v
           Logs, Videos, and Rosbag
```

The diagram describes the intended project pipeline. Exact ROS topic names, message types, frame IDs, and launch dependencies are documented alongside the verified implementation as they are finalized.

## Autonomy Pipeline

### 1. Mapping

The mapping stage provides a spatial representation of the racing environment. The map is used by the global planner to reason about the drivable region and obstacles.

Mapping documentation and related assets are stored in [mapping/](mapping/).

Items to document for each map:

- Track or environment name.
- Map image and metadata files.
- Map resolution and origin.
- Occupied and free-space thresholds.
- Coordinate frame and map alignment.
- RViz2 visualization.
- Mapping or map-loading procedure.

**Evidence:** map files, configuration, RViz2 screenshots, and a mapping demonstration.

### 2. Global Path Planning

The global planner calculates a route through the mapped environment. The project planning workflow uses a graph-search approach (Dijkstra-based planning) to find a route between selected start and goal locations.

The planner should be evaluated for:

- Whether the route stays within the drivable area.
- Whether obstacles and occupied map cells are avoided.
- Whether the start and goal are represented correctly.
- Whether the generated waypoint sequence is suitable for smoothing.
- Whether the route can be reproduced using the documented map and parameters.

Implementation, configuration, and route artifacts belong in [path_planning/](path_planning/).

**Evidence:** planner source code, parameters, generated route, and RViz2 visualization.

### 3. Path Smoothing

A raw global route may contain sharp changes in direction or waypoint spacing that are unsuitable for a vehicle moving at speed. The smoothing stage converts the planned waypoints into a more continuous trajectory.

The project workflow includes PCHIP (Piecewise Cubic Hermite Interpolating Polynomial) interpolation for waypoint smoothing. The resulting trajectory is exported as a CSV file for use by the controller.

The documentation for this stage should include:

- Original waypoint format.
- Smoothing algorithm and interpolation settings.
- Output waypoint format and column definitions.
- Sampling resolution and trajectory length.
- A comparison of raw and smoothed paths.
- Checks that the smoothed trajectory remains within the track boundaries.

Implementation and trajectory data belong in [path_smoothing/](path_smoothing/).

**Evidence:** source waypoints, smoothing script, output CSV, and trajectory plot.

### 4. Vehicle Control

The controller tracks the smoothed trajectory and publishes drive commands to the simulated vehicle.

The current controller development is based on:

- **Pure Pursuit** for geometric path tracking and steering calculation.
- **PID-based speed regulation** for controlling the vehicle's longitudinal speed.
- Steering and speed constraints to keep commands within configured limits.
- ROS 2 topics for receiving vehicle information and publishing drive commands.

Controller behavior depends on correct path coordinates, vehicle localization, topic connections, and controller parameters. These interfaces must be checked in the running ROS 2 graph before an experiment is considered valid.

Controller source code, launch files, and configuration belong in [control/](control/).

**Evidence:** controller implementation, parameter configuration, runtime logs, and simulator video.

### 5. Lap Counting and Timing

Lap counting and timing are used to evaluate the driving challenges.

The evaluation system should:

- Detect and count completed laps.
- Measure each lap independently.
- Identify the fastest valid lap.
- Preserve the lap-time data for later analysis.
- Distinguish a completed valid run from an interrupted or invalid run.

The exact lap-detection method and validity conditions should be documented with the implementation. Lap-time measurements must come from actual runs rather than estimates.

## Repository Structure

```text
F1TENTH-Autonomous-Racing/
|
|-- README.md
|-- .gitignore
|
|-- docs/
|   |-- system_architecture.md
|   |-- installation.md
|   |-- testing_protocol.md
|
|-- mapping/
|   |-- README.md
|   |-- maps/
|   |-- config/
|   |-- launch/
|
|-- path_planning/
|   |-- README.md
|   |-- scripts/
|   |-- config/
|   |-- launch/
|
|-- path_smoothing/
|   |-- README.md
|   |-- scripts/
|   |-- waypoints/
|
|-- control/
|   |-- README.md
|   |-- f1tenth_pid_controller/
|   |-- launch/
|   |-- config/
|
|-- rosbag/
|   |-- README.md
|
|-- results/
|   |-- README.md
|   |-- lap_times.csv
|   |-- test_1/
|   |-- test_2/
|
|-- videos/
    |-- README.md
```

Directories such as `maps/`, `scripts/`, `config/`, and `launch/` are reserved for the corresponding project files as they are added. The repository currently contains documentation and placeholders; not every implementation directory is populated yet.

## Development Environment

The target development environment is:

| Component | Environment |
|---|---|
| Operating system | Ubuntu 22.04 |
| Robotics middleware | ROS 2 Humble |
| Programming language | Python 3 |
| Visualization | RViz2 |
| Simulation | AutoDRIVE simulator |
| Build system | colcon |

Package-specific dependencies and exact setup instructions are maintained in [docs/installation.md](docs/installation.md).

## Build and Run Workflow

The general ROS 2 workspace workflow is:

1. Open a terminal in the project workspace.
2. Source the ROS 2 Humble environment.
3. Install package dependencies.
4. Build the workspace with colcon.
5. Source the workspace's install setup file.
6. Start the simulator and required ROS 2 nodes.
7. Verify topics, transforms, and controller publishers before enabling autonomous motion.
8. Start the planned experiment and save its logs and evidence.

Typical workspace commands:

```bash
source /opt/ros/humble/setup.bash

# From the ROS 2 workspace root:
rosdep install --from-paths src --ignore-src -r -y
colcon build

source install/setup.bash
```

These are general ROS 2 workspace commands. The exact package launch commands and required parameters must match the launch files present in the checked-out project and are documented after verification.

## Evaluation and Results

The project is evaluated against the supplied requirements.

### Test 1 — Ten consecutive laps without wall collision

**Objective:** Complete ten consecutive laps without colliding with a wall.

Evidence should include:

- A video showing the complete run.
- Lap counter output showing ten completed laps.
- Controller or simulator logs.
- A record of whether any wall collision occurred.
- The parameter configuration and source-code version used.

### Test 2 — Fastest valid lap

**Objective:** Identify the fastest valid lap from the required ten-lap evaluation.

Evidence should include:

- Lap-time records for the run.
- The fastest valid lap clearly identified.
- A video showing the relevant lap.
- The controller configuration and source-code version.

### Repository evaluation checklist

| Category | Requirement / evidence | Maximum points | Status |
|---|---|---:|---|
| Mapping | Map and mapping evidence | 10 | In progress |
| Path Planning | Global planner and route evidence | 10 | In progress |
| Path Smoothing | Smoothing implementation and trajectory evidence | 10 | In progress |
| Control | Controller implementation and tracking evidence | 10 | In progress |
| Test 1 | Ten consecutive laps without wall collision | 10 | Pending |
| Test 2 | Fastest valid lap | 10 | Pending |
| ROS 2 Rosbag | Recorded and verifiable ROS 2 data | 10 | Pending |
| **Total of listed items** | | **70** | |

The table reflects the seven items supplied for this repository. If the official marking scheme contains additional criteria, they should be added from that document rather than assumed.

### Lap-time results

Measured lap times will be maintained in [results/lap_times.csv](results/lap_times.csv).

| Run | Lap 1 | Lap 2 | Lap 3 | Lap 4 | Lap 5 | Lap 6 | Lap 7 | Lap 8 | Lap 9 | Lap 10 | Fastest |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Test run 1 | — | — | — | — | — | — | — | — | — | — | — |

A dash indicates that a verified measurement has not yet been entered. Do not interpret blank values as successful laps.

## ROS 2 Data Recording

ROS 2 bag recordings are used to preserve experiment data for later inspection and analysis.

For each recording, include:

- Run identifier and date.
- ROS 2 distribution and simulator configuration.
- Recording command.
- Topic names and message types.
- Recording duration and storage size.
- Output of `ros2 bag info`.
- Related lap-time CSV and video link.

Recording only the topics required for the experiment can reduce storage usage and make the dataset easier to inspect. Large bag files may need to be shared as external downloadable archives rather than committed directly to GitHub.

See [rosbag/README.md](rosbag/README.md) for the recording documentation.

## Demonstration Videos

Video evidence will be indexed in [videos/README.md](videos/README.md).

The planned demonstrations are:

| Video | What it should demonstrate |
|---|---|
| Mapping | Track map and map visualization |
| Global path planning | Generated route on the map |
| Path smoothing | Raw route compared with smoothed trajectory |
| Vehicle control | Autonomous trajectory tracking |
| Lap timing | Lap counter and measured lap times |
| Test 1 | Full ten-lap run with no wall collision |
| Test 2 | Fastest valid lap and its measured time |

Video links will be added after the corresponding recordings are available.

## Reproducibility

Each experiment should be traceable to the exact software and configuration that produced it. Record the following information:

1. Git commit hash.
2. Map and track configuration.
3. Planner and smoothing parameters.
4. Controller parameters and speed limits.
5. Simulator settings and starting pose.
6. ROS 2 topics and coordinate frames used.
7. Lap times and collision status.
8. Rosbag location and video evidence.

A run should be repeated using the same documented configuration before its result is treated as reproducible.

## Current Development Status

| Component | Current focus |
|---|---|
| Mapping | Organizing map assets and configuration |
| Global path planning | Integrating and documenting route generation |
| Path smoothing | Integrating waypoint processing and CSV output |
| Vehicle control | Developing and validating trajectory tracking |
| Lap evaluation | Verifying automatic lap counting and timing |
| Rosbag | Establishing a repeatable recording procedure |
| Evidence | Collecting screenshots, logs, videos, and measured results |

This status table is intended to be updated as implementation and testing are completed. A component should be marked complete only when its code and supporting evidence are present in the repository.

## References

- [ROS 2 Documentation](https://docs.ros.org/en/humble/)
- [F1TENTH](https://f1tenth.org/)
- [AutoDRIVE](https://autodrive.org/)

---

**Project:** F1TENTH Autonomous Racing  
**Middleware:** ROS 2 Humble  
**Simulator:** AutoDRIVE  
**Repository:** [F1TENTH-Autonomous-Racing](https://github.com/lengocnhuquynh1404/F1TENTH-Autonomous-Racing)
