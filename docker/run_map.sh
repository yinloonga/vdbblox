#!/bin/bash
# One VDBblox run on a bag: run_map.sh NAME BAG CONFIG.yaml [key=value ...]
# env: PLAY_RATE (0.5, README), SKIP (0), SIM_TIME (0; upstream does not set
# use_sim_time), LOCKSTEP (0; N = no playback, one ESDF update after every N clouds, nothing else running),
# FIXED (0; 1 = the node built with patches/fixes.patch)
set -u
SUFFIX=""; [ "${FIXED:-0}" = 1 ] && SUFFIX=_fixed
NAME=$1; BAG=$2; CFG=$3; shift 3
OUT=${OUT_DIR:-/out}; mkdir -p "$OUT/$NAME"; LOG=$OUT/$NAME/node.log
roscore -p "$ROS_MASTER_PORT" > "$OUT/$NAME/roscore.log" 2>&1 & CORE=$!
until rosparam list > /dev/null 2>&1; do sleep 0.5; done
[ "${SIM_TIME:-0}" = 1 ] && rosparam set /use_sim_time true
rosparam load "/catkin_ws/src/vdbblox_ros/config/param/$CFG" /
for kv in "$@"; do rosparam set "/${kv%%=*}" "${kv#*=}"; done
echo "[run] $NAME fixed=${FIXED:-0} config=$CFG overrides: $* rate=${PLAY_RATE:-0.5} load: $(cut -d' ' -f1-3 /proc/loadavg)"
NODE_BIN=/catkin_ws/devel/lib/vdbblox_ros/vdbblox_eval$SUFFIX
export OUT_PREFIX=$OUT/$NAME/map OMP_WAIT_POLICY=passive
if [ "${LOCKSTEP:-0}" != 0 ]; then
  rosparam set /update_esdf_every_n_sec 0.0   # no timer; updateESDF still selects the final update
  LOCKSTEP_BAG=$BAG LOCKSTEP_N=$LOCKSTEP "$NODE_BIN" __name:=vdbblox > "$LOG" 2>&1; echo "[run] node exit code $?"
else
  "$NODE_BIN" __name:=vdbblox > "$LOG" 2>&1 & NODE=$!
  sleep 4
  rosbag play -q --clock -r "${PLAY_RATE:-0.5}" -s "${SKIP:-0}" "$BAG" < /dev/null
  kill -INT "$NODE" 2>/dev/null; wait "$NODE"; echo "[run] node exit code $?"
fi
echo "[run] finished, load: $(cut -d' ' -f1-3 /proc/loadavg)"
kill -INT "$CORE"; wait "$CORE" 2>/dev/null
sed -n '/\[eval\] final timings/,$p' "$LOG" | grep -vE '^\[update_list_\]|^\[delete_list_\]'
