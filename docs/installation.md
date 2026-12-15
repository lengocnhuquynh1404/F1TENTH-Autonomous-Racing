# Installation and prerequisites

Target: Ubuntu 22.04, ROS 2 Humble, Python 3, colcon, RViz2 and AutoDRIVE.

Clone this repository for documentation and source snapshots:

```bash
git clone https://github.com/lengocnhuquynh1404/F1TENTH-Autonomous-Racing.git
```

The repository does not yet include the complete AutoDRIVE ROS 2 Bridge, teacher planner, ROS package scaffolding, map or waypoint data. Use the already configured development workspace (`~/autodrive_ws`) and preserve its actual installed source. Dependencies for the included Python scripts include NumPy, SciPy, PyYAML, Pillow, and (for the controller) ROS 2 Python and message packages.

In an established workspace, after installing required dependencies:

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
colcon build --symlink-install --packages-select f1tenth_pid_controller
source install/setup.bash
```

See [F2 runtime workflow](f2_run_workflow.md). Do not claim a fresh clone is independently runnable until the missing package and data assets are added.
