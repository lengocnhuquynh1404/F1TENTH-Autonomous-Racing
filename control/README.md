# Vehicle Control — F2 V3.4 Clean Lap Report

[Controller source snapshot](source/pid_controller_node.py) · [Example parameters](config/pid_f2_v34.example.yaml) · [Runtime guide](../docs/f2_run_workflow.md)

## Control strategy

Adaptive Pure Pursuit calculates a steering target using a forward trajectory point; lookahead varies with curvature and speed, subject to configured bounds. A curvature-dependent speed target feeds a longitudinal PID and feedforward throttle calculation. The V3.4 soft throttle cap and slew-rate limit constrain throttle. In the supplied example, integral and derivative speed gains are zero; the code supports tuning both.

The node uses direct IPS position, IMU orientation and throttle feedback. It publishes Float32 steering and throttle commands and a visualization path. Safety checks include stale/asynchronous IPS/IMU, stale feedback, excessive feedback, map clearance, trajectory validity, tracking/heading error, overspeed and arming conditions. A latched fault requires stopping and restarting after repositioning.

The lap counter uses forward arc-length progress, departure from the start zone and return after a minimum lap time. The report shows count, current/last/fastest/average/total lap time and status. Counted laps are not independent collision certification.

## Recommended test parameters

| Parameter | Value |
|---|---:|
| base_speed | 9.00 |
| min_speed | 5.00 |
| max_throttle | 0.036 |
| min_lookahead_m | 0.80 |
| debug_logging | false |
| enable_motion at startup | false |

Normalized throttle is not a physical speed. The separate observed 0.037 trial is documented under [results](../results/). The example YAML is adapted from the development V3.4 defaults with portable home paths and logging disabled; apply the test overrides in the runtime guide. It has not been verified as the exact installed run configuration.

## Source and evidence

The Python file is the available clean lap-report development snapshot, not a complete ROS package. Archive the exact installed package (including package.xml, setup metadata and launch file), YAML and waypoint CSV used for the final run. Keep protection enabled. Controller demonstration video and original logs remain pending.
