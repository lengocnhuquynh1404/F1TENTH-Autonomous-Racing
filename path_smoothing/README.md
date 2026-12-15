# Path Smoothing — F2 V3

Two offline development scripts are included:

- [smooth_f2_v3.py](scripts/smooth_f2_v3.py): parametric cubic spline search with SciPy `splprep/splev`; preserves endpoints using an affine correction, evaluates map-based sampled footprint clearance and curvature, and exports approximately 0.05 m spaced waypoints.
- [close_f2_v3.py](scripts/close_f2_v3.py): fits a cubic spline to the open route and searches quintic-Hermite closure segments matching position, tangent direction and curvature. Candidates are checked against center and approximate footprint clearance, sampled curvature and seam heading discontinuity before a closed CSV is written.

The reported selected candidate uses radius 0.30 m and smoothing sigma 0.120 m. The reported closed output contains 704 rows including the repeated start (703 unique points), length 35.102 m. The output CSV columns are `index,x,y,yaw_rad`; coordinates are metres, yaw in radians.

## Reproduce with the original inputs

Run in the Python environment containing NumPy, SciPy, PyYAML and Pillow. The scripts expect the original F2 map and candidate path CSVs in the established workspace layout.

```bash
python3 path_smoothing/scripts/smooth_f2_v3.py --workspace "$HOME/autodrive_ws"
python3 path_smoothing/scripts/close_f2_v3.py --workspace "$HOME/autodrive_ws"
```

The closure script refuses to overwrite an existing closed path. Preserve the prior output and inspect the new candidate report; an open path is not approved for driving. Offline clearance screening uses an approximate footprint and does not certify collision-free motion.

## Evidence status

Source snapshots added. Actual planner input CSVs, map, final `closed_path.csv`, candidate report, trajectory plots and demonstration video remain to be archived. Exact equivalence to the installed experiment files has not been verified.
