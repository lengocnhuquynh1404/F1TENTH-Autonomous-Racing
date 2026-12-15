# Installation

## Target environment

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- RViz2
- AutoDRIVE / F1TENTH simulator

## Setup

1. Install and source ROS 2 Humble using the official ROS 2 installation guide.
2. Create or enter the project workspace.
3. Place the required ROS 2 packages under the workspace source directory.
4. Install package dependencies with `rosdep` where applicable.
5. Build the workspace with `colcon build`.
6. Source the workspace install setup file.
7. Start the simulator and the required ROS 2 nodes using the launch files documented by each package.

## Project-specific commands

Add the verified repository clone URL, dependency list, exact build commands, launch commands, and required simulator configuration here. Commands are intentionally not guessed because package names and launch-file availability must match the checked-in source.
