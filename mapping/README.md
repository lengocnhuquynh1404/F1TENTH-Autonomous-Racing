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

## Explanation and source code

[occupancy_grid.py](occupancy_grid.py) contains the original map-loading and clearance class extracted from the existing F2 closure implementation, plus a new offline inspection CLI. It uses the pre-existing map, not live map generation.

1. Read map YAML metadata and load its referenced grayscale image.
2. Convert image intensity I to occupancy probability: p = 1 - I/255 for negate=0, or p = I/255 otherwise. Only pixels with p < free_thresh are traversable; unknown cells are treated as obstacles.
3. Convert world coordinates to pixels using col = floor((x - ox)/r) and row = H - 1 - floor((y - oy)/r), where r is map resolution. The row inversion accounts for the image's downward y-axis.
4. Compute Euclidean distance to the nearest non-free cell, including the map boundary, and multiply by resolution to obtain approximate metric clearance.
5. Transform sampled points of the assumed vehicle footprint by its heading and evaluate their minimum clearance. Outside-map points receive zero clearance.

```bash
python3 -m mapping.occupancy_grid ~/autodrive_ws/F1tenth_Map/f2.yaml \
  --point -0.231 7.580
```

This script requires the actual map and NumPy, SciPy, Pillow and PyYAML. The extracted implementation assumes an unrotated trinary map. The CLI is new and has not been tested against F2. It provides code for map representation and processing, not the missing original map acquisition/SLAM code.

## Evidence still required

Archive the original map YAML and referenced image, the map acquisition or loading code and launch/configuration files, the virtual-wall planning map and image, a map screenshot and video. Keep YAML image paths portable and do not replace the original map with the planning-only map. The actual map files and the original mapping procedure have not been provided to this repository update.
