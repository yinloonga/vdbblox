#!/bin/bash
# VDBblox headless demo on the start of the Cow-and-Lady bag (dataset of the README).
#   shipped: config/param/CowAndLady.yaml as it is (sliding window, ESDF within 0.5 m of the camera)
#   global:  the same with update_local:=false (whole TSDF, for the surface error against the ground truth)
#   fixed:   "global" with docker/patches/fixes.patch, for comparison only
# Clouds are fed in lock-step, with one ESDF update after every 10 key frames (1 s of the bag).
# PASS (code as released): every key-frame cloud integrated; surface RMSE (mesh weight of the yaml, 10) <= 5 cm
# and RMSE of the ESDF to the exact distance transform of its own occupied voxels <= 5 cm (one voxel).
set -u
HERE=/catkin_ws/docker; DATA=${DATA_DIR:-/data}; export OUT_DIR=${OUT_DIR:-/out}
BASE=https://www.research-collection.ethz.ch/server/api/core/bitstreams
BAG_URL=${BAG_URL:-$BASE/bfb68f88-fcb2-4e09-aa53-434d9162cef5/content}
BAG_BYTES=${BAG_BYTES:-1500000000}
BAG=${BAG:-$DATA/cow_kf3.bag}; GT=${GT:-$DATA/cow_and_lady_gt.ply}

if [ ! -s "$GT" ]; then
  echo "[demo] $GT is missing: take cow_and_lady_gt.ply from voxblox_cow_extras.zip on the dataset page,"
  echo "[demo] https://doi.org/10.3929/ethz-b-000721636, and put it in the folder mounted at $DATA"
  echo "[demo] RESULT: FAIL (no ground truth)"; exit 1
fi
if [ ! -s "$BAG" ]; then
  RAW=$DATA/raw/cow_prefix.bag; mkdir -p "$DATA/raw" "$DATA/idx"
  echo "[demo] downloading the first $BAG_BYTES bytes of data.bag (4.8 GB)"
  for _ in $(seq 5); do
    HAVE=$(stat -c %s "$RAW" 2>/dev/null || echo 0); [ "$HAVE" -ge "$BAG_BYTES" ] && break
    curl -fL -sS -r "$HAVE-$((BAG_BYTES - 1))" "$BAG_URL" >> "$RAW" || sleep 20
  done
  # Truncated bag: clear the index position, rebuild the index, then keep every 3rd cloud (kf_interval of the
  # config) uncompressed; bz2 decompression during playback is slower than real time.
  python3 "$HERE/unindex_bag.py" "$RAW" && rosbag reindex -q --output-dir "$DATA/idx" "$RAW" \
    && python3 "$HERE/filter_bag.py" "$DATA/idx/cow_prefix.bag" "$BAG" /camera/depth_registered/points 3 4.4 \
         /kinect/vrpn_client/estimated_transform && rm -rf "$DATA/idx" \
    || { echo "[demo] RESULT: FAIL (bag preparation)"; exit 1; }
fi
rosbag info "$BAG" | grep -E "duration|msgs"

export LOCKSTEP=10
"$HERE/run_map.sh" demo_shipped "$BAG" CowAndLady.yaml kf_interval=1.0 | tee "$OUT_DIR/demo_shipped.txt"
"$HERE/run_map.sh" demo_global "$BAG" CowAndLady.yaml kf_interval=1.0 update_local=false updateESDF=false | tee "$OUT_DIR/demo_global.txt"
FIXED=1 "$HERE/run_map.sh" demo_fixed "$BAG" CowAndLady.yaml kf_interval=1.0 update_local=false updateESDF=false | tee "$OUT_DIR/demo_fixed.txt"
{
  python3 "$HERE/eval_maps.py" "$GT" "$OUT_DIR/demo_shipped/map" 0.05 0.1 1e-4 shipped
  python3 "$HERE/eval_maps.py" "$GT" "$OUT_DIR/demo_global/map" 0.05 0.1 10 global
  python3 "$HERE/eval_maps.py" "$GT" "$OUT_DIR/demo_fixed/map" 0.05 0.1 10 fixed
} | tee "$OUT_DIR/demo_eval.txt"

python3 - "$OUT_DIR" <<'PY'
import re
import sys

out = sys.argv[1]
ev = open(out + "/demo_eval.txt").read()


def rmse(label, key):
    m = re.search(r"\[%s\] %s .*?rmse_cm=([\d.]+)" % (label, key), ev)
    return float(m.group(1)) if m else float("nan")


frames = []
for name in ("shipped", "global"):
    m = re.search(r"received=(\d+) queued=(\d+) integrated=(\d+)", open("%s/demo_%s.txt" % (out, name)).read())
    frames.append(tuple(map(int, m.groups())) if m else (0, 0, -1))
surf, esdf = rmse("global", "surface"), rmse("shipped", "esdf_edt")
ok = all(q > 0 and q == i for _, q, i in frames) and surf <= 5.0 and esdf <= 5.0
print("[demo] clouds (received, queued, integrated): shipped %s, global %s" % (frames[0], frames[1]))
print("[demo] with fixes.patch: surface RMSE %.2f cm (not part of the criterion)" % rmse("fixed", "surface"))
print("[demo] as released: surface RMSE to the ground truth %.2f cm (<= 5; nan = no surface); ESDF RMSE to its exact distance transform %.2f cm (<= 5)" % (surf, esdf))
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
PY
