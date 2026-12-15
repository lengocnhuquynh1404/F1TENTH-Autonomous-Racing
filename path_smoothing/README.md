# Path Smoothing — F2 V3

**[Detailed code explanation — functions, code excerpts and execution flow](CODE_EXPLANATION.md)**

Two offline development scripts are included:

- [smooth_f2_v3.py](scripts/smooth_f2_v3.py): parametric cubic spline search with SciPy `splprep/splev`; preserves endpoints using an affine correction, evaluates map-based sampled footprint clearance and curvature, and exports approximately 0.05 m spaced waypoints.
- [close_f2_v3.py](scripts/close_f2_v3.py): fits a cubic spline to the open route and searches quintic-Hermite closure segments matching position, tangent direction and curvature. Candidates are checked against center and approximate footprint clearance, sampled curvature and seam heading discontinuity before a closed CSV is written.

The reported selected candidate uses radius 0.30 m and smoothing sigma 0.120 m. The reported closed output contains 704 rows including the repeated start (703 unique points), length 35.102 m. The output CSV columns are `index,x,y,yaw_rad`; coordinates are metres, yaw in radians.

## Algorithm explanation and implementation

**Input:** open candidate CSV with x,y coordinates. **Output:** closed trajectory with index,x,y,yaw_rad.

The smoothing script parameterizes points by normalized cumulative arc length and fits a cubic parametric B-spline with smoothing budget s = N sigma². It searches twelve sigma values for each of two planner radii. An affine correction preserves the start and goal. Derivatives give heading atan2(y',x') and curvature |x'y''-y'x''|/(x'²+y'²)^(3/2). Candidate paths are resampled at approximately 0.05 m intervals; clearance is evaluated densely on both the spline and exported polyline.

Open candidate acceptance requires at least 0.10 m sampled footprint clearance, maximum curvature at most 1.40 per metre, zero sampled collisions and start heading error at most 0.25 rad. The highest-scoring candidate favors greater clearance, fewer near-wall samples and lower curvature.

The closure script fits a cubic spline to the selected open route and searches tail trims and quintic Hermite bridges. Position, tangent direction and signed curvature are matched at both ends. It checks the complete exported closed route against the original map: minimum sampled body clearance 0.10 m, center clearance 0.20 m, curvature at most 1.40 per metre and seam heading kink at most 0.44 rad. These checks are geometric screening, not a guarantee of safe dynamic tracking.

See the actual implementations: [fit and candidate selection](scripts/smooth_f2_v3.py) and [bridge and final validation](scripts/close_f2_v3.py).

## Reproduce with the original inputs

Run in the Python environment containing NumPy, SciPy, PyYAML and Pillow. The scripts expect the original F2 map and candidate path CSVs in the established workspace layout.

```bash
python3 path_smoothing/scripts/smooth_f2_v3.py --workspace "$HOME/autodrive_ws"
python3 path_smoothing/scripts/close_f2_v3.py --workspace "$HOME/autodrive_ws"
```

The closure script refuses to overwrite an existing closed path. Preserve the prior output and inspect the new candidate report; an open path is not approved for driving. Offline clearance screening uses an approximate footprint and does not certify collision-free motion.

## Evidence status
<img width="1765" height="2966" alt="F2_V3_Closed_Path" src="https://github.com/user-attachments/assets/57421d40-4541-4b8c-a693-f353c639f70d" />
