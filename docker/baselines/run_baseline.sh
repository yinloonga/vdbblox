#!/bin/bash
# One baseline run: run_baseline.sh NAME METHOD BAG DATASET(cow|mai) [key=value ...]
#   METHOD: voxblox | fiesta | voxedt | voxfield   (servers of the Voxfield repository)
set -u
NAME=$1; METHOD=$2; BAG=$3; DS=$4; shift 4
source /ws/devel/setup.bash
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-11311}; export ROS_MASTER_URI=http://localhost:$ROS_MASTER_PORT
ROS_HOME=$(mktemp -d); export ROS_HOME
OUT=${OUT_DIR:-/out}; mkdir -p "$OUT/$NAME"; LOG=$OUT/$NAME/node.log; CFG=/ws/src/voxfield/voxblox_ros/cfg
roscore -p "$ROS_MASTER_PORT" > "$OUT/$NAME/roscore.log" 2>&1 & CORE=$!
until rosparam list > /dev/null 2>&1; do sleep 0.5; done
rosparam set /use_sim_time true
rosparam load "$CFG/calib/${DS}_calib.yaml" /voxblox_node
rosparam load "$CFG/param/${DS}_param.yaml" /voxblox_node
for kv in pointcloud_queue_size=1000 publish_slices=false publish_robot_model=false "$@"; do
  rosparam set "/voxblox_node/${kv%%=*}" "${kv#*=}"
done
MAP=(pointcloud:=/camera/depth_registered/points transform:=/kinect/vrpn_client/estimated_transform)
[ "$DS" = mai ] && MAP=(pointcloud:=/velodyne_points)
echo "[run] $NAME method=$METHOD overrides: $* rate=${PLAY_RATE:-0.5} load: $(cut -d' ' -f1-3 /proc/loadavg)"
"/ws/devel/lib/voxblox_ros/${METHOD}_server" __name:=voxblox_node -alsologtostderr "${MAP[@]}" > "$LOG" 2>&1 & NODE=$!
sleep 4
rosbag play -q --clock -r "${PLAY_RATE:-0.5}" -s "${SKIP:-0}" "$BAG" < /dev/null
echo "[run] bag finished, load: $(cut -d' ' -f1-3 /proc/loadavg)"
# The node is single-threaded: the service answers once the queued clouds are integrated.
M=$OUT/$NAME/map; rm -f "$M.tsdf" "$M.esdf"
rosservice call --wait /voxblox_node/save_map "file_path: '$M.tsdf'" > /dev/null
rosservice call --wait /voxblox_node/save_esdf_map "file_path: '$M.esdf'" > /dev/null
grep VmHWM "/proc/$NODE/status"
kill -INT "$NODE"; wait "$NODE"; kill -INT "$CORE"; wait "$CORE" 2>/dev/null
/ws/devel/lib/vbx_dump/vbx_dump "$M.tsdf" "$M.esdf" "$M" 2>&1 | tail -n 1
echo "[run] frames: $(grep -c 'timings:' "$LOG")"
awk '/SM Timing/{buf=""} {buf=buf $0 "\n"} END{printf "%s", buf}' "$LOG" | grep -E "integrate|esdf|occ|ptcloud" | head -40
