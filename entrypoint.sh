#!/bin/bash

# ROS setup
source /opt/ros/melodic/setup.bash
source /jackal_ws/devel/setup.bash

# Fix GLIBC/NVIDIA library conflict
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu/mesa:/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH

# Conda env for safe_control (Python 3.9 with all dependencies)
export PATH="/opt/miniconda/envs/safe_control/bin:/opt/miniconda/bin:/venv/bin:$PATH"

# So "from safe_control.xxx import yyy" works
export PYTHONPATH="/jackal_ws/src/ICRA_sub:/jackal_ws/src/ICRA_sub/safe_control:$PYTHONPATH"

# ROS logging
export ROS_LOG_DIR=/tmp/ros_logs
mkdir -p /tmp/ros_logs

cd /jackal_ws/src/the-barn-challenge
exec ${@:1}
