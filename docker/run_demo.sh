#!/bin/bash
# Headless dslam demo: decentralized visual SLAM simulation (DVPR + RelPose +
# DGS) on the authors' intermediate files, driven by GNU Octave.
# Expects /data laid out by docker/fetch_data.sh; writes results to /out.
set -u
DATA=${DATA:-/data}
OUT=${OUT:-/out}
DATASET=${DATASET:-kitti}
NUM_ROBOTS=${NUM_ROBOTS:-10}
MAX_STEPS=${MAX_STEPS:-0}
MIN_DIST_GV=${MIN_DIST_GV:-10}
SEQ=00
[ "$DATASET" = stata ] && SEQ=${STATA_SEQ:-2012-01-25}
RUN_OUT="$OUT/${DATASET}_${NUM_ROBOTS}robots_mdgv${MIN_DIST_GV}"
mkdir -p "$RUN_OUT"
cd "$RUN_OUT" || exit 1
rm -f temp_request.txt temp_result.txt temp_lock.txt

echo "[demo] dataset=$DATASET seq=$SEQ robots=$NUM_ROBOTS max_steps=$MAX_STEPS min_dist_gv=$MIN_DIST_GV"
echo "[demo] $(octave-cli --version | head -1); host nproc=$(nproc)"
for f in "$DATA/$DATASET/$SEQ/dslam/netvlad_feats.bin" "$DATA/robotcar_netvlad_feats"; do
  [ -e "$f" ] || { echo "[demo] missing $f (run docker/fetch_data.sh)"; echo "[demo] RESULT: FAIL"; exit 1; }
done

# Geometric verification (RelPose) server from the catkin workspace. It only
# needs ROS when debug flags are given; keep it off any shared ROS master anyway.
export ROS_MASTER_URI=http://localhost:$((11300 + ${ROS_DOMAIN_ID:-0}))
"$VRS_BIN" temp_request.txt temp_result.txt temp_lock.txt > verification_server.log 2>&1 &
VRS_PID=$!
trap 'kill $VRS_PID 2>/dev/null' EXIT

export DSLAM_DATASET_PATH="$DATA/$DATASET" DSLAM_SEQUENCE_ID="$SEQ" DSLAM_DATA_TYPE="$DATASET" \
       DSLAM_NUM_ROBOTS="$NUM_ROBOTS" DSLAM_DVPR_TRAIN="$DATA/robotcar_netvlad_feats" \
       DSLAM_OUT="$RUN_OUT" DSLAM_MAX_STEPS="$MAX_STEPS" DSLAM_MIN_DIST_GV="$MIN_DIST_GV"
start=$(date +%s)
octave-cli -q --no-window-system /opt/dslam_octave/run_dslam.m 2>&1 | grep -v "^ans = \|^$" | tee octave.log
rc=${PIPESTATUS[0]}
echo "[demo] octave exit code $rc after $(( $(date +%s) - start )) s; verification requests served: $(grep -c 'Processing query' verification_server.log 2>/dev/null)"
ls plots 2>/dev/null | sed 's/^/[demo] plot: /'
if [ "$rc" = 0 ] && grep -q "^\[dslam\] OK" octave.log && [ -s plots/data-time.png ] && [ -s plots/accuracy.png ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
