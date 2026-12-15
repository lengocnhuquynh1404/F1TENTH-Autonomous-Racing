# F2 simulator — four-terminal workflow

These commands assume the existing working AutoDRIVE and controller packages, Python virtual environment, original map and closed CSV are installed locally. The included source snapshots alone do not supply those dependencies. Use the same middleware environment across all terminals. Do not mix the standard Bridge environment with an unverified alternative DDS configuration.

## Terminal 1 — Bridge

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
source install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1
export F2_SKIP_CAMERA=1
ros2 launch autodrive_f1tenth simulator_bringup_rviz.launch.py \
  2>&1 | tee ~/autodrive_ws/bridge_test_fast.log
```
1. ```ros2 launch autodrive_f1tenth simulator_bringup_rviz.launch.py```
ros2 launch: runs a ROS 2 launch file, which can start multiple nodes at once.
autodrive_f1tenth: the name of the ROS 2 package (from the AutoDRIVE project for the F1TENTH car).
simulator_bringup_rviz.launch.py: a launch file (written in Python) inside that package. Judging by its name, it typically brings up the connection to the simulator (the bridge between the simulator and ROS 2) and also opens RViz to visualize data (LiDAR, camera, odometry, TF, etc.).
2. ```2>&1```
Linux has 2 output streams: stdout (1) and stderr (2).
2>&1 redirects stderr into stdout, so both normal logs and error logs go through the same stream.
This matters for ROS 2 because most ros2 launch logs (INFO, WARN, ERROR) are printed to stderr. Without 2>&1, tee would not capture them.
3. ```| tee ~/autodrive_ws/bridge_test_fast.log```
```| (pipe)```: sends all output of the command on the left to the command on the right.
```tee```: both prints to the screen and writes to a file.
```~/autodrive_ws/bridge_test_fast.log```: the log file saved in the autodrive_ws workspace folder. The name suggests you are testing the bridge in a "fast" mode.
Connect the simulator to the Bridge. The camera-skip option only has an effect if supported by the installed Bridge. Close unnecessary visualization windows to reduce load.

## Terminal 2 — Controller

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
source install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1
ros2 launch f1tenth_pid_controller pid_control_launch.py \
  params_file:=$HOME/autodrive_ws/config/pid_f2_v34.yaml \
  waypoints_csv_path:=$HOME/autodrive_ws/waypoints_f2_v3_closed/closed_path.csv \
  2>&1 | tee ~/autodrive_ws/pid_test_f2_v34_fast.log
```
Parameter commands

They are chained with &&, so they run in order and stop at the first failure.

Parameter	Value	Likely meaning
enable_motion	false	Motion disabled (safety flag)
min_speed	0.0, then 5.00	Minimum speed
base_speed	9.00	Nominal/target speed
max_throttle	0.036	Upper limit on throttle command
min_lookahead_m	0.85	Minimum lookahead distance, in meters (pure-pursuit style)
debug_logging	false	Turns off verbose debug logs
Leave this terminal running. Wait for fresh IPS/IMU and valid DRY RUN.

## Terminal 3 — Configure

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
source install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1
ros2 param set /pid_controller_node enable_motion false &&
ros2 param set /pid_controller_node min_speed 0.0 &&
ros2 param set /pid_controller_node base_speed 9.00 &&
ros2 param set /pid_controller_node min_speed 5.00 &&
ros2 param set /pid_controller_node max_throttle 0.036 &&
ros2 param set /pid_controller_node min_lookahead_m 0.85 &&
ros2 param set /pid_controller_node debug_logging false
```
Parameter commands

They are chained with &&, so they run in order and stop at the first failure.

Parameter	Value	Likely meaning
enable_motion	false	Motion disabled (safety flag)
min_speed|	0.0, then 5.00|	Minimum speed|
base_speed|	9.00|	Nominal/target speed|
max_throttle|	0.036|	Upper limit on throttle command|
min_lookahead_m|	0.85|	Minimum lookahead distance, in meters (pure-pursuit style)|
debug_logging|	false|	Turns off verbose debug logs|
## Terminal 4 — ROS 2 bag

Follow the [recording guide](../rosbag/f2_recording.md) before enabling motion. Confirm all five subscriptions and a stable dry run. If sensors become stale with recording enabled, stop and diagnose instead of bypassing guards.

## Start and stop

With the vehicle at Start, valid DRY RUN, healthy sensors, no fault and Autonomous enabled in the simulator, use Terminal 3:

```bash
ros2 param set /pid_controller_node enable_motion true
```
```ros2 param set```: sets the value of a parameter on a live node.
```/pid_controller_node```: the full name of the target node (the leading / means it is in the root namespace). The node must already be running.
enable_motion: the name of the parameter to change.
```true```: the new value. ROS 2 infers the type from the text, so true becomes a boolean.
What it likely does

The name suggests that pid_controller_node has a safety flag. While enable_motion is false, the node probably computes control but does not send drive commands (speed/steering) to the car. Setting it to true allows the car to actually move. This is a common pattern so the car does not drive off unexpectedly at startup.
After completing the run, or immediately if tracking becomes unsafe:

```bash
ros2 param set /pid_controller_node enable_motion false
```

Turn off Autonomous. Stop the recorder with Ctrl+C to finalize its metadata. Save logs, parameter dump, exact source revision and video. A latched fault requires a safe restart after repositioning.
