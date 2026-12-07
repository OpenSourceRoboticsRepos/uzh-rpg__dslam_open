---
venue: ICRA
year: 2018
repo: uzh-rpg__dslam_open
url: https://github.com/uzh-rpg/dslam_open
commit: 3428893
paper: Data-Efficient Decentralized Visual SLAM
languages: MATLAB, C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/fetch_data.sh, docker/catkin_stubs/{gflags_catkin,ceres_catkin}, docker/octave/{run_dslam.m,compat/*.m,overrides/*.m}
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: downloaded kitti.zip (145 MB) + robotcar_netvlad_feats.zip (414 MB) + KITTI odometry poses/calib zips (2 MB); stata.zip (650 MB) optional
demo: GNU Octave 4.2 port of decentr_sim.m on KITTI 00 split into 10 robots - DVPR, RelPose via the C++ verification_request_server, async DGS via runDistributedMapper, data/ATE accounting and paper plots
run_command: docker build -t osrr/uzh-rpg__dslam_open:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=368 -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
result: success
result_detail: "KITTI 00, 10 robots, 1738 keyframes: all 10 robots merged into one component; tau_mdg=10 m: 3.55 MB total (DOpt 1.23, DVPR 0.84, RelPose 1.47), final ATE 3.71 m; tau_mdg=0 (Table I): 9.72 MB, ATE 3.76 m; tau_mdg=60 m (Fig. 1): 2.08 MB, ATE 4.02 m (paper: ~2 MB, ATE ~4 m)"
fixes: GTSAM b7c695f needs -include iostream/posix_time and a boost::optional fix; distributed-mapper feature/logging only on CogRob fork and references missing checkOutliers.cpp; catkin deps pinned, SSH URLs to https, gflags/ceres catkin stubs, system glog/protobuf wrappers; DLib/Pangolin pre-cloned (ExternalProject git failure), DLib OpenCV3 commit; DBoW2 opencv_nonfree link and SURF demo removed; ORB-SLAM2 gcc7 includes, g2o Eigen 3.3 PermutationMatrix, OpenCV link libs; -include numeric for dslam; Octave shims (pdist2 Smallest, parfeval/gcp, save -v7.3) and 6 ported .m files (simulated clock for async DGS, unclosed g2o files, int64 key parsing, nested functions, yyaxis)
image_size: 2.95 GB
build_minutes: 25
work_minutes: 85
date: "2026-12-07"
---

## Summary

dslam_open simulates decentralized visual SLAM: the ORB-SLAM2 visual odometry (VO) of KITTI 00 is split into 10 sub-trajectories ("robots") that are played back at the same time. Each robot runs three parts: decentralized visual place recognition (DVPR, with NetVLAD cluster centres per robot), relative pose estimation (RelPose, geometric verification in a C++ server) and distributed Gauss-Seidel pose-graph optimisation (DOpt, `runDistributedMapper`). Every transmitted byte is counted.

The simulation is a MATLAB pipeline. MATLAB is not available, so it runs under GNU Octave 4.2.2 in a ROS Melodic image, with documented shims and ported files. The C++ parts (catkin workspace with ORB-SLAM2, DBoW2 and the dslam executables, plus GTSAM and distributed-mapper) build headless with 3 jobs.

The demo uses the authors' intermediate files (VO output and NetVLAD features), so neither NetVLAD nor TensorFlow is run. On KITTI 00 with 10 robots:
- All 10 robots merge into one connected component.
- The final ATE is 3.7-4.0 m. The paper says it "stabilizes around a value of 4 meters".
- Total traffic is about 2.1 MB with tau_mdg = 60 m (paper Fig. 1: "only around 2MB in total").
- Total traffic is about 9.7 MB with the Table I default tau_mdg = 0, where DOpt and RelPose dominate as in Fig. 5.

## Repository

- `dslam/matlab/`: the simulation (`decentr_sim.m` cell script, `runSimulationAndSave.m`, DVPR/RelPose/DGS/accuracy/plot functions).
- `dslam/src/`: catkin C++ (`dataset_to_vo` ORB-SLAM2 VO front end, `verification_request_server`, `batch_process_verification_request`).
- `rpg_common*`: utility packages.
- `dependencies.yaml`: vcstool list (SSH URLs).
- External: GTSAM @ b7c695f and distributed-mapper `feature/logging`. That branch exists only on the `CogRob/distributed-mapper` fork; the README's `CognitiveRobotics` repo only has `master`.
- Downloads from rpg.ifi.uzh.ch work without registration (redirect to download.ifi.uzh.ch). sha1 values match the README for kitti.zip and stata.zip.
- KITTI 00 ground-truth poses and `times.txt` come from the direct S3 links of the KITTI odometry page (`data_odometry_poses.zip`, `data_odometry_calib.zip`). No login was needed. Raw KITTI images are not needed.

## Steps

1. Read the README and the MATLAB pipeline. `getVOData`/`parseAllData` need `<root>/poses/00.txt` and `<root>/00/times.txt` in addition to kitti.zip. `assignClusterCenters` needs the RobotCar NetVLAD features (414 MB) for the DVPR clustering. MATLAB-only items found:
   - `parfeval`/`gcp`/`parpool` for asynchronous DGS;
   - `pdist2(...,'Smallest',1)`;
   - `kmeans`, `lsqnonlin`;
   - `yyaxis`, `save -v7.3`;
   - a nested-function handle in `alignTrajs.m`;
   - `export_fig`.
2. Dockerfile on `ros:melodic-ros-base-bionic` (expired ROS apt key refreshed). Build errors and fixes:
   - GTSAM b7c695f with gcc 7 / boost 1.65: `'cout' was not declared`, then `'posix_time' ... does not name a type`. Fixed with `-include iostream -include boost/date_time/posix_time/posix_time.hpp` (warnings silenced with `-w`; the 2 MiB BuildKit log limit was hiding the errors).
   - GTSAM: `no match for operator= (boost::optional<const VariableSlots&> ... boost::optional<VariableSlots>)`. Patched `JacobianFactor.cpp` in the clone.
   - distributed-mapper: `Cannot find source file: scripts/checkOutliers.cpp`. Removed that target. Only `runDistributedMapper` is built, as in the README.
   - catkin dependencies cloned at their last commits before 2018-06-01, with `git@github.com:` rewritten to https. `gflags_catkin` and `ceres_catkin` became stubs that export the Ubuntu libraries. The 2018 `glog_catkin` and `protobuf_catkin` build glog and protobuf 2.6.1 with autotools and `make -j8` (`aclocal: No such file`), so their later versions, which use the system libraries, are used instead.
   - `dlib_catkin` ExternalProject: `Failed to get the hash for HEAD`. DLib and Pangolin are pre-cloned and given to ExternalProject as `SOURCE_DIR`. The pinned DLib 330bdc1 needs `opencv2/legacy` (OpenCV 2.4), so DLib 12b1002 (2017-12, OpenCV 3 includes) is used. Pangolin `-j 8` was changed to `-j 3`, with video off.
   - DBoW2 links `opencv_nonfree` and builds a SURF demo. The link and the demo were removed; the library uses no nonfree API.
   - ORB-SLAM2:
     - `'map' in namespace 'std' does not name a template type` and `usleep` missing: includes added;
     - Eigen 3.3 `YOU_MIXED_DIFFERENT_NUMERIC_TYPES` in g2o `linear_solver_eigen.h`: PermutationMatrix index type set to `int`;
     - undefined `cv::FAST`: link `opencv_features2d`, `calib3d` and the other OpenCV modules it needs;
     - `-march=native` removed.
   - dslam: `'iota' is not a member of 'std'` in `sim_3_solver.cpp`. Fixed with the workspace compile flag `-include numeric`; the upstream file is untouched.
   - Result: all 18 build steps OK. The image is 2.95 GB; the build took about 25 min overall at -j3.
3. Octave port in `docker/octave/`. The upstream path is first in the load path; `overrides/` and `compat/` shadow it.
   - `compat/`:
     - `pdist2` with `'Smallest'`, because the statistics 1.3.0 version lacks it;
     - `parfeval`/`gcp`/`parpool`/`wait`: synchronous futures that record their wall-clock duration;
     - `save`: maps `-v7.3` to Octave binary (`save: Unrecognized option '-v7.3'`).
   - `kmeans` comes from octave-statistics and `lsqnonlin` from octave-optim.
   - `overrides/`:
     - `runSimulationAndSave.m`: the real-time `pause` was replaced by a simulated clock `OSRR_SIM_TIME = stream time`; no live plotting.
     - `manageAsyncGaussSeidel.m`: a DGS future counts as running until the simulated clock passes launch time + measured DGS duration. This emulates the asynchronous MATLAB parfeval DOpt; its frequency depends on host speed, as in the original.
     - `alignTrajs.m`: subfunctions instead of a nested-function handle.
     - `readDecentrStateFromOptG2oFiles.m`: Octave `textscan('%d64')` goes through double and corrupted the 64-bit gtsam keys (7061644215716939411 was read as ...937728). The key is now parsed exactly.
     - `plotAccuracy.m`: two stacked subplots instead of `yyaxis`.
     - `writeDecentrStateToG2oFiles.m`: the upstream function never closes its g2o files. Octave buffers them, so `runDistributedMapper` read empty or truncated graphs (`Graph is disconnected: Copying initial to optimized`, then `dlmread: unable to open file 'dgs_data/6/trace_overall_error.txt'`). The files are now closed.
   - Driver `run_dslam.m`: same steps and parameters as `decentr_sim.m` (minus NetVLAD extraction). Plots are written with `print -dpng`, which needs ghostscript with the gnuplot toolkit. `exit()` was removed because it aborts Octave 4.2 when called from a script.
4. Runs (host load average 12-20 on 16 cores; container `--cpus=3`, about 1 core used): see Result.

## Result

Default demo (KITTI 00, 10 robots, tau_mdg = 10 m as in `decentr_sim.m`; full pipeline from the intermediate files including parseAllData/splitAndSave/generateDecentrFrameStream; 127 s wall time, load average ~15):

```
[dslam] frames in stream: 1738, VO end time 62.7 s
[dslam] data transmitted: DOpt 1.233 MB, DVPR 0.842 MB, RelPose 1.471 MB, total 3.545 MB
[dslam] accepted place matches (both directions): 107, DGS runs: 34
[dslam] matched groups at end: 1
[dslam] optimized group 1: robots [1   2   3   4   5   6   7   8   9  10], 1738 frames, ATE 3.71 m
[dslam] total wall time 127 s (simulation 68 s)
[dslam] OK
[demo] octave exit code 0 after 127 s; verification requests served: 130
[demo] RESULT: PASS
```

tau_mdg parameter variants, compared with the paper:

| tau_mdg | DOpt | DVPR | RelPose | total | final ATE | paper |
|---|---|---|---|---|---|---|
| 0 m (Table I) | 5.41 MB | 0.84 MB | 3.47 MB | 9.72 MB | 3.76 m | Fig. 5: DOpt and RelPose dominate, axis up to 8 MB; Fig. 7: ATE about 4 m |
| 10 m (code default) | 1.23 MB | 0.84 MB | 1.47 MB | 3.55 MB | 3.71 m | Fig. 8/9: trend of falling traffic |
| 60 m (Fig. 1) | 0.23 MB | 0.84 MB | 1.02 MB | 2.08 MB | 4.02 m | Fig. 1: "only around 2MB in total" |

The tau_mdg = 0 run took 90 s (load average 12) and the 60 m run 56 s (load average 10).

The plots match the paper qualitatively: `<out>/kitti_10robots_mdgv*/plots/{map,data-time,data-robots,accuracy}.png`.
- The map shows all 10 trajectories aligned to the dashed ground truth, as in Fig. 4.
- The accuracy plot (tau_mdg = 0) shows connected components merging between about 25 s and 52 s. The ATE jumps to about 25 m at the merge near 39 s and then settles around 3.7 m. The paper reports the most pronounced merge "around second 39" and a stabilisation "around a value of 4 meters".
- DVPR traffic is the same in all variants (0.84 MB), because it does not depend on tau_mdg.

Stata 2012-01-25: also runs and ends with `[demo] RESULT: PASS`; see Limitations.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/uzh-rpg__dslam_open.git
cd uzh-rpg__dslam_open
docker build --progress=plain -t osrr/uzh-rpg__dslam_open:demo .
docker/fetch_data.sh <data>          # ~560 MB of downloads, no registration
docker run --rm --cpus=3 --name osrr_dslam -e ROS_DOMAIN_ID=368 \
  -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
# paper variants:
docker run --rm --cpus=3 -e MIN_DIST_GV=0  -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
docker run --rm --cpus=3 -e MIN_DIST_GV=60 -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
```

Outputs go to `<out>/kitti_10robots_mdgv<X>/`: `summary.txt`, `plots/*.png`, `results.mat`, `octave.log`, `verification_server.log`. Cached `.mat` files are written into `<data>/kitti/00/dslam/`.

## Limitations / notes

- MATLAB was replaced by GNU Octave 4.2.2 (Ubuntu 18.04 package). Every incompatibility is handled by a shim in `docker/octave/compat/` or a ported copy in `docker/octave/overrides/`, each with a header comment explaining the change. Upstream files are not modified.
- Asynchronous DOpt (MATLAB Parallel Toolbox) is emulated: each DGS runs synchronously and its result becomes visible after its measured wall-clock duration on a simulated clock. The original replays the stream in real time with `pause`. The number of DGS episodes therefore depends on host speed, as it does in the original, and the DOpt byte counts are not bit-identical to the paper.
- k-means clustering of the DVPR centres and the whole simulation are nondeterministic in the original too (README).
- `export_fig` PDF export was replaced by PNG `print`, and live visualisation was dropped (headless).
- Not run: NetVLAD extraction (intermediate files used, as instructed), `dataset_to_vo` (ORB-SLAM2 on raw KITTI images; it builds but the raw images are not needed), and the `param_studies.m` sweeps beyond the three tau_mdg values.
- Stata 2012-01-25 was also run (`fetch_data.sh <data> stata`, `-e DATASET=stata`, 10 robots, tau_mdg = 10 m, robust relpose parameters for Stata from `decentr_sim.m`). It took 477 s, of which 210 s was text parsing of the 371 MB descriptor file in Octave; load average about 20. Output: 5755 frames, total 4.11 MB (DOpt 0.37, DVPR 2.78, RelPose 0.96); 112 place matches; all robots matched into one group, but the last DGS covered two components (robots 1-8: ATE 9.42 m; robots 9-10: ATE 8.20 m). The paper gives no Stata numbers to compare with (it shows only the ground truth in Fig. 10), so this is reported as a smoke test only.
- `-march=native` was removed from ORB-SLAM2/g2o so the image is portable. Several catkin dependencies use later commits than 2018 because of the autotools-from-source build failures described in Steps.
