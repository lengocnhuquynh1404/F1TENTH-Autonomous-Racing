# F1TENTH Autonomous Racing — F2

**ROS 2 Humble · AutoDRIVE · Global path planning · Adaptive Pure Pursuit · PID speed control**

This project develops a map-based racing pipeline for the F1TENTH-style vehicle in the AutoDRIVE simulator. Its objectives are ten consecutive laps without wall contact and the fastest valid lap in the required ten-lap run.

> **Project status:** The repository includes the four technical explanations, source-code snapshots and a reported ten-lap dataset. The exact deployed source, original map/planner assets, collision status and ROS 2 bag evidence still require verification.

## Assignment — explanations and source code (40 points)

The four required technical sections are indexed directly below. Each section contains its algorithm explanation and links to Python source.

| Required category | Explanation | Code | Source status |
|---|---|---|---|
| Mapping (10) | [Map representation and processing](mapping/README.md) | [occupancy_grid.py](mapping/occupancy_grid.py) | Extracted map-processing logic; original map acquisition and assets pending |
| Path planning (10) | [A* algorithm](path_planning/README.md) | [reference_astar.py](path_planning/reference_astar.py) | Independent reference only; exact teacher planner pending |
| Path smoothing (10) | [Spline and closure methods](path_smoothing/README.md) | [smooth_f2_v3.py](path_smoothing/scripts/smooth_f2_v3.py), [close_f2_v3.py](path_smoothing/scripts/close_f2_v3.py) | Development snapshots |
| Control (10) | [Adaptive Pure Pursuit and PID](control/README.md) | [pid_controller_node.py](control/source/pid_controller_node.py), [parameters](control/config/pid_f2_v34.example.yaml) | Development snapshot |

The reference A* and inspection CLI were added for explanation and offline comparison; neither is evidence of the original F2 test. The actual map, authorized course planner source, trajectory CSV and demonstration evidence must be archived for the final submission.

## Detailed code explanations

Each walkthrough includes excerpts from the checked-in Python files, direct source-line links, inputs and outputs, and explanations of individual functions and decisions.

| Assignment component | Detailed code walkthrough |
|---|---|
| Mapping | [MapCheck, occupancy conversion and clearance](mapping/CODE_EXPLANATION.md) |
| Path planning | [A* search, priority queue and route export](path_planning/CODE_EXPLANATION.md) |
| Path smoothing | [Spline fitting, candidate checks and closed-loop construction](path_smoothing/CODE_EXPLANATION.md) |
| Control | [ROS callbacks, Pure Pursuit, PID, safety guards and lap timing](control/CODE_EXPLANATION.md) |

## Demonstration video

[Watch the submitted F1TENTH demonstration on YouTube](https://youtu.be/ImKODHwE1F0?si=--eYJZbXnhDeOvJb) · [Original video link](link%20youtube)

The video URL was supplied in the repository; its contents and collision status have not been independently verified.

## Experimental results — ten reported laps

| Metric | Value calculated from the current CSV |
|---|---:|
| Completed laps | 10 / 10 |
| Fastest lap | **42.300 s** |
| Average lap | 43.070 s |
| Slowest lap | 43.800 s |
| Total lap time | 430.700 s |
| Run identifier in CSV | f2_037 |

<details>
<summary>Individual lap times</summary>

| Lap | Time (s) |
|---:|---:|
| 1 | 42.300 |
| 2 | 42.750 |
| 3 | 43.000 |
| 4 | 43.800 |
| 5 | 42.900 |
| 6 | 43.000 |
| 7 | 43.300 |
| 8 | 42.950 |
| 9 | 42.900 |
| 10 | 43.800 |

</details>

Source: [lap-time CSV](results/f2_throttle037_observed.csv). The separately maintained [run summary](results/f2_observed_run.md) reports a different mean, total and slowest lap; the table above is calculated directly from the individual CSV entries. Reconcile the discrepancy with the original controller log before final submission. Ten counted laps alone do not establish a collision-free run. The throttle and exact installed configuration should be checked against the run log.

## System architecture

```text
Offline: F2 occupancy map -> Global planner -> Spline smoothing
         -> Checked closed trajectory CSV
Runtime: AutoDRIVE -> Bridge -> IPS / IMU / throttle feedback
         -> Adaptive Pure Pursuit + PID -> Steering / throttle commands
         -> AutoDRIVE vehicle
Evidence: Controller lap report + ROS 2 bag + simulator video
```

The controller uses IPS and IMU directly rather than TF as its control pose. RViz2 and TF are available for visualization. Read [system architecture](docs/system_architecture.md).

## Autonomy pipeline

| Stage | Method and artifact | Documentation |
|---|---|---|
| Mapping | F2 occupancy-grid YAML and map image; clearance screening | [Mapping](mapping/) |
| Global path planning | A* workflow reported during development; teacher-supplied planner source still to be archived | [Path planning](path_planning/) |
| Path smoothing | Cubic spline candidate search, clearance and curvature screening, quintic-Hermite loop closure | [Path smoothing](path_smoothing/) |
| Vehicle control | Adaptive Pure Pursuit, feedforward PID speed regulation, safety guards | [Control](control/) |
| Lap evaluation | Progress-based lap detection, current/last/fastest/average/total time | [Results](results/) |
| Data recording | LiDAR, steering, throttle, TF and TF Static | [Rosbag](rosbag/) |

## Repository structure

```text
mapping/                   Map procedure and required map assets
path_planning/             Planner procedure and required source/data
path_smoothing/scripts/   Offline spline and loop-closure source
control/source/           F2 V3.4 Clean Lap Report source snapshot
control/config/           Example ROS 2 parameters
docs/                     Installation, runtime, architecture, testing
rosbag/                   Recording workflow and QoS configuration
results/                  Reported partial-run data and evidence notes
videos/                   Video evidence index
```

## Build and run

Ubuntu 22.04, ROS 2 Humble, Python 3, colcon and AutoDRIVE. NumPy, SciPy, PyYAML and Pillow are required by the included Python source.

The checked-in controller is a source snapshot, not a complete installable ROS package. The existing AutoDRIVE workspace and controller package, actual map and closed CSV are required before running the simulator. See [installation](docs/installation.md) and the [four-terminal F2 workflow](docs/f2_run_workflow.md).

The documented runtime procedure includes the test parameter settings; confirm the precise values against the original experiment log before associating them with the results. Configured speed targets are not actual measured vehicle speeds. Motion remains disabled until a valid dry run, fresh sensors and the correct starting pose are confirmed.

## Evaluation and evidence

| Category | Points | Evidence status |
|---|---:|---|
| Mapping | 10 | Map-processing code and explanation added; actual map, acquisition procedure and video pending |
| Path planning | 10 | A* reference code and explanation added; exact teacher planner, generated route and video pending |
| Path smoothing | 10 | Python snapshots added; inputs, final CSV, plot and video pending |
| Control | 10 | Python snapshot, example parameters and run instructions added; full package and video pending |
| ROS 2 bag | 10 | Recording instructions and QoS example added; recording archive and message counts pending |
| Test 1 — ten consecutive collision-free laps | 10 | Ten completed laps reported; collision-free status pending verification |
| Test 2 — fastest valid lap | 10 | 42.300 s fastest in current CSV; final validity pending verification |
| Total listed criteria | 70 | Completion requires supporting evidence |

The assessment requires actual code, explanations and videos for each autonomy stage. This table does not award marks. See the [testing protocol](docs/testing_protocol.md), [video index](videos/) and [recording guide](rosbag/f2_recording.md).

## Reproducibility and limitations

Preserve each run's exact source commit, map, input/output waypoints, parameters, simulator setup, original logs, bag metadata and video. Source snapshots included here were inspected from development files; the precise installed revision used for the reported laps has not been independently matched. No final collision-free claim is made from lap timing alone. Sensor and tracking protection must remain enabled.

## References

- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [F1TENTH](https://f1tenth.org/)
- [AutoDRIVE](https://autodrive.org/)
