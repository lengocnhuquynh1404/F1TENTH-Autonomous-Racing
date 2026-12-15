# Global Path Planning

**[Detailed code explanation — functions, code excerpts and execution flow](CODE_EXPLANATION.md)**

The reported F2 development workflow uses the course-provided A* global planner. A* evaluates path cost and a heuristic estimate to the goal on the mapped drivable region. The exact planner source must be archived and inspected to confirm its implementation, heuristic, connectivity and obstacle-inflation method.

The local planner entry point was reported as `~/Global_Planner/src/f1tenth-global-planner-autodrive/scripts/plan_and_smooth.py`. The planning map includes a virtual wall to discourage an undesired shortcut. Candidate routes for radii 0.25 and 0.30 m were passed to the next offline smoothing stage.

## Inputs and outputs

- Occupancy-grid YAML and image; original and planning-only variants.
- Start near (-0.231, 7.580), yaw approximately pi; confirm the actual planner start and goal.
- Waypoint CSV inputs for [smoothing](../path_smoothing/): `waypoints_f2_v3_r0.25_f1/smoothed_path.csv` and `waypoints_f2_v3_r0.30_f1/smoothed_path.csv`.

## Explanation and reference source code

[reference_astar.py](reference_astar.py) is a newly written independent offline reference implementation of A*. It is NOT the course-provided planner and was NOT used to produce the reported F2 lap times. It does not replace the actual planner source.

A* orders cells by f(n) = g(n) + h(n), with g the accumulated path cost and h the Euclidean distance to the goal. The reference uses eight-connected neighbors, unit cost for axial moves and sqrt(2) for diagonal moves. The Euclidean heuristic is consistent with these costs. Diagonal moves cannot cross a blocked corner. A priority queue stores candidates and a parent dictionary reconstructs the route.

The occupancy grid from [Mapping](../mapping/occupancy_grid.py) is screened by a configurable clearance radius plus half a cell diagonal. The resulting search produces an OPEN polyline of cell centers; it is not a dynamically feasible race trajectory or an exact start/goal-pose match. The separate smoothing and loop-closure stage checks curvature and sampled footprint clearance.

To inspect usage from the repository root:

```bash
python3 -m path_planning.reference_astar --help
python3 -m unittest path_planning.test_reference_astar
```

The command accepts an existing map YAML, explicit start and goal world coordinates, clearance radius and a new output CSV. Synthetic-grid tests are included but have not been executed in the target environment. Do not replace the racing CSV with the reference output.

## Pending evidence
[Uploading smoothed_path.csv…]()

<img width="448" height="842" alt="path_overlay" src="https://github.com/user-attachments/assets/b530c7d3-76db-40ac-b3bb-e776d52330cb" />
