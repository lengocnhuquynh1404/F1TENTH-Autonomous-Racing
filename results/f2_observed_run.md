# F2 observed performance — interrupted trial

Reported controller log values, transcribed from the 0.037 throttle trial. Original full logs, video, collision status and exact source revision have not been independently verified.

| Metric | Result |
|---|---:|
| Completed laps | 8 / 10 |
| Fastest completed lap | 37.450 s |
| Mean completed lap | 37.650 s |
| Slowest completed lap | 37.850 s |
| Sum of completed lap times | 301.200 s |

[Per-lap CSV](f2_throttle037_observed.csv)

During the ninth lap, the controller reported SENSOR STOP: IPS/IMU stale or asynchronous, with ips_age=0.72s, imu_age=0.71s and skew=0.00s. The run does not satisfy the final ten-lap test. The 0.036 configuration is preferred for further testing; do not attribute these 0.037 results to it.

Remaining evidence: original logs, recorded video with collision verification, exact parameter dump and commit, map and trajectory artifacts, completed ten-lap trial and the ROS 2 bag archive with metadata.
