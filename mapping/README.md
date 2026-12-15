# Mapping — F2 occupancy grid

The F2 controller and smoothing tools use a previously available occupancy map rather than running SLAM during the race. The development workspace used:

| Item | Reported value |
|---|---|
| Original map YAML | `~/autodrive_ws/F1tenth_Map/f2.yaml` |
| Resolution | 0.05 m/pixel |
| Origin (x, y, yaw) | [-4.95, -8.99, 0] |
| Planning-only map | `f2_walled.yaml` |

Confirm these values against the actual map YAML before reproducing the run. The planning-only virtual wall prevents an unwanted short route; use the original map for trajectory and live clearance checks.

The available [smoothing code](../path_smoothing/scripts/smooth_f2_v3.py) and [controller](../control/source/pid_controller_node.py) demonstrate occupancy-image interpretation and Euclidean distance-transform clearance checks. They are not the original mapping/SLAM implementation.

## Evidence still required

Archive the original map YAML and referenced image, the map acquisition or loading code and launch/configuration files, the virtual-wall planning map and image, a map screenshot and video. Keep YAML image paths portable and do not replace the original map with the planning-only map. The actual map files and the original mapping procedure have not been provided to this repository update.
