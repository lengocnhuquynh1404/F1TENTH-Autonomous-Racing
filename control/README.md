# Vehicle Control — F2 V3.4 Clean Lap Report

**[Detailed code explanation — functions, code excerpts and execution flow](CODE_EXPLANATION.md)**

[Controller source snapshot](source/pid_controller_node.py) · [Example parameters](config/pid_f2_v34.example.yaml) · [Runtime guide](../docs/f2_run_workflow.md)

## Control strategy

Adaptive Pure Pursuit calculates a steering target using a forward trajectory point. In the included implementation, positive curvature gain shortens lookahead in curves; speed-based expansion is applied only if the lookahead curvature gain equals zero. A curvature-dependent speed target feeds a longitudinal PID and feedforward throttle calculation. The V3.4 soft throttle cap and slew-rate limit constrain throttle. In the supplied example, integral and derivative speed gains are zero; the code supports tuning both.

The node uses direct IPS position, IMU orientation and throttle feedback. It publishes Float32 steering and throttle commands and a visualization path. Safety checks include stale/asynchronous IPS/IMU, stale feedback, excessive feedback, map clearance, trajectory validity, tracking/heading error, overspeed and arming conditions. A latched fault requires stopping and restarting after repositioning.

The lap counter uses forward arc-length progress, departure from the start zone and return after a minimum lap time. The report shows count, current/last/fastest/average/total lap time and status. Counted laps are not independent collision certification.

## Algorithm explanation and implementation

**State estimation:** IPS supplies position, IMU supplies heading. Speed is estimated from IPS displacement and receipt-time intervals; it is not independently calibrated simulator speed. Throttle feedback is monitored separately.

**Lateral control:** the nearest trajectory point is located, then a forward target is selected. With local target offset y_L, actual target distance L_d and wheelbase L, the steering angle is atan2(2 L y_L, L_d²). The requested lookahead is max(lookahead_floor, min_lookahead / (1 + lookahead_curve_gain × curvature)). The angle is bounded and converted to normalized steering, then rate limited.

**Longitudinal control:** desired speed is clamp(base_speed / (1 + curvature_gain × braking_curvature), min_speed, base_speed). An optional CSV speed profile further limits it. The target is reduced as sensor data ages. The conservative speed guard is the maximum of the filtered and latest IPS speed estimates. PID error equals target minus speed guard; the correction is added to feedforward, then clipped to the maximum throttle and the soft speed cap. Throttle increases are rate limited, reductions can be immediate, and overspeed forces zero throttle (not active braking).

**Protection:** the control callback checks map/path validity, sensor ages and skew, feedback, body clearance, and tracking distance/heading before issuing nonzero commands. DRY RUN publishes zero commands. Sensor or tracking failures while armed can latch the fault; restart only after repositioning and checking data.

**Lap evaluation:** track_lap accumulates signed cyclic arc-length progress, requires leaving and returning to the start zone, more than 85% of path length and a minimum elapsed time. The counter and timing report do not certify absence of wall contact.

Read [PIDControllerNode.control, track_lap and report_laps](source/pid_controller_node.py#L434-L598) for the implementation. The tested source version on the simulator must still be matched to this snapshot.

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
