#!/bin/bash
# Private roscore port, so that parallel containers never meet.
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-11311}
export ROS_MASTER_URI=http://localhost:$ROS_MASTER_PORT
export ROS_HOME=${ROS_HOME:-$(mktemp -d)}
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
source /catkin_ws/devel/setup.bash
exec "$@"
