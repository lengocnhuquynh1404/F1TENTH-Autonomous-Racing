# Global Path Planning

The reported F2 development workflow uses the course-provided A* global planner. A* evaluates path cost and a heuristic estimate to the goal on the mapped drivable region. The exact planner source must be archived and inspected to confirm its implementation, heuristic, connectivity and obstacle-inflation method.

The local planner entry point was reported as `~/Global_Planner/src/f1tenth-global-planner-autodrive/scripts/plan_and_smooth.py`. The planning map includes a virtual wall to discourage an undesired shortcut. Candidate routes for radii 0.25 and 0.30 m were passed to the next offline smoothing stage.

## Inputs and outputs

- Occupancy-grid YAML and image; original and planning-only variants.
- Start near (-0.231, 7.580), yaw approximately pi; confirm the actual planner start and goal.
- Waypoint CSV inputs for [smoothing](../path_smoothing/): `waypoints_f2_v3_r0.25_f1/smoothed_path.csv` and `waypoints_f2_v3_r0.30_f1/smoothed_path.csv`.

## Pending evidence

Add the exact authorized teacher planner source with attribution and license, command/parameters, raw output CSV, route visualization and video. No replacement planner is represented as the actual implementation.
