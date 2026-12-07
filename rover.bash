#!/bin/bash
# Start the rover: camera stream + ROS control stack (one launch, Ctrl+C stops both).
# Extra arguments pass through, e.g.:  ~/rover.bash video_host:=192.168.1.7   or   dry_run:=true
source /opt/ros/jazzy/setup.bash
source /home/dev/rover_ws/install/setup.bash
exec ros2 launch rover_bringup rover.launch.py "$@"
