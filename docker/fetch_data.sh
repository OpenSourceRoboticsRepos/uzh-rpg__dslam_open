#!/bin/bash
# Download the dslam intermediate files (no registration needed) and arrange them
# as expected by dslam/matlab (dataset_path/<seq>/dslam, dataset_path/<seq>/times.txt,
# dataset_path/poses/<seq>.txt). Usage: docker/fetch_data.sh <data_dir> [stata]
set -e
D=${1:?usage: fetch_data.sh <data_dir> [stata]}
mkdir -p "$D/dl" && cd "$D/dl"
U=https://download.ifi.uzh.ch/rpg/web/datasets/dslam
get() { [ -s "$2" ] || curl -fSL -o "$2" "$1"; }
get $U/kitti.zip kitti.zip                                   # 145 MB, sha1 f5f39202...
get $U/robotcar_netvlad_feats.zip robotcar_netvlad_feats.zip # 414 MB (DVPR clustering)
# KITTI odometry ground-truth poses + timestamps (direct links of the KITTI odometry page)
get https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_poses.zip data_odometry_poses.zip
get https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_calib.zip data_odometry_calib.zip
sha1sum kitti.zip robotcar_netvlad_feats.zip
cd "$D"
unzip -q -o dl/kitti.zip
unzip -q -o dl/robotcar_netvlad_feats.zip
mkdir -p kitti/poses
unzip -q -o -j dl/data_odometry_poses.zip dataset/poses/00.txt -d kitti/poses
unzip -q -o -j dl/data_odometry_calib.zip dataset/sequences/00/times.txt -d kitti/00
if [ "${2:-}" = stata ]; then
  cd dl && get $U/stata.zip stata.zip && cd .. && unzip -q -o dl/stata.zip   # 650 MB
fi
echo "data ready in $D"
