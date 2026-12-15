# System Architecture

## Offline pipeline

Original occupancy map -> planning-only virtual-wall map -> reported A* global planner -> candidate waypoints -> cubic spline smoothing and quintic-Hermite closure -> validated closed CSV.

The original occupancy map is used for clearance checks. The global planner implementation and map data must still be archived.

## Runtime interfaces

| Interface | Topic | Type in controller source |
|---|---|---|
| Position | /autodrive/f1tenth_1/ips | geometry_msgs/msg/Point |
| Orientation | /autodrive/f1tenth_1/imu | sensor_msgs/msg/Imu |
| Throttle feedback | /autodrive/f1tenth_1/throttle | std_msgs/msg/Float32 |
| Steering command | /autodrive/f1tenth_1/steering_command | std_msgs/msg/Float32 |
| Throttle command | /autodrive/f1tenth_1/throttle_command | std_msgs/msg/Float32 |
| Path visualization | /smoothed_path | nav_msgs/msg/Path |

These interfaces are from the included controller snapshot; verify the live graph, actual frames and additional sensor types on the installed simulator. The controller estimates speed from IPS samples and uses IMU yaw. The map frame is configured as map, the vehicle frame as f1tenth_1. TF is recorded for visualization, not used as the controller's pose source.

The lap report runs periodically and after each counted lap. Bag recording runs alongside the controller and may increase transport and CPU load. The exact source revision deployed in the simulator should be captured with every experiment.
