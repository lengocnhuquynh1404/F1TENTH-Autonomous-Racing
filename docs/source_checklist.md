# Final submission — source provenance

The technical explanations and source links are organized in the main README. Do not label reference implementations as the exact software used for recorded results.

| Category | Current code | Still required from the Ubuntu workspace |
|---|---|---|
| Mapping | Extracted MapCheck | Original F2 map YAML and referenced image, map acquisition/loading source and configuration |
| Planning | Independent A* reference | Authorized teacher planner, including imported modules, parameters and generated route |
| Smoothing | Archived V3 scripts | Original candidate CSVs, exact selected closed_path.csv, report and plot |
| Control | Clean lap-report snapshot | Exact installed ROS package, actual pid_f2_v34.yaml and launch file |

Locate the local assets (read-only):

```bash
ls -l ~/autodrive_ws/F1tenth_Map/
ls -l ~/Global_Planner/src/f1tenth-global-planner-autodrive/scripts/
ls -l ~/autodrive_ws/waypoints_f2_v3_closed/
ls -l ~/autodrive_ws/config/pid_f2_v34.yaml
ls -l ~/f1tenth_pid_controller/src/f1tenth_pid_controller/
```

Review files for credentials, personal paths, licensing and third-party attribution before publishing them. Keep original input and planning-only virtual-wall maps distinguishable. Record the precise experiment commit; do not publish large bag archives through ordinary Git history.
