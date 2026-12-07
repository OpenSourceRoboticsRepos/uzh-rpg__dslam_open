# CLAUDE.md

## What this is

Code of "Data-Efficient Decentralized Visual SLAM" (Cieslewski, Choudhary, Scaramuzza, ICRA 2018).
A *simulated* decentralized visual SLAM system: a monocular VO stream (ORB-SLAM2 with loop closure
disabled) of one dataset sequence is split into N sub-trajectories ("robots") that are played back
simultaneously. Each robot runs
- **DVPR** (decentralized visual place recognition): NetVLAD vector of each keyframe sent to the one
  robot owning the nearest NetVLAD cluster centre (centres from k-means on Oxford RobotCar features);
- **RelPose**: if DVPR matched, visual-word ids + 3D landmarks are sent to the matched robot, which
  runs geometric verification (C++ `verification_request_server`, ORB-SLAM2 Sim3/ceres);
- **DOpt**: distributed Gauss-Seidel pose-graph optimisation (`runDistributedMapper` of
  CognitiveRobotics/CogRob distributed-mapper, branch `feature/logging`), run asynchronously per
  connected component.
Every transmitted byte is accounted per component and robot pair; accuracy (ATE per connected
component) is evaluated over time.

## Layout

- `dslam/matlab/` - the whole simulation (MATLAB). Entry point: `decentr_sim.m` (cell script).
  Key files: `runSimulationAndSave.m` (main loop), `stepDecentrState.m`,
  `simulateDecentrPlaceRecognition.m` (DVPR), `simulateDecentrVerification.m` (RelPose, talks to the
  C++ server through `temp_request.txt` / `temp_result.txt` / `temp_lock.txt` in the cwd),
  `manageAsyncGaussSeidel.m` + `runSyncGaussSeidel.m` (DOpt via g2o files + `runDistributedMapper`),
  `evalAccuracy.m`, `plot*.m`, `param_studies.m`.
- `dslam/src/` - catkin C++: `dataset_to_vo` (ORB-SLAM2 VO front end on raw images),
  `verification_request_server`, `batch_process_verification_request`; `stata_unbag.py`.
- `rpg_common/`, `rpg_common_ros/` - RPG utility catkin packages.
- `dependencies.yaml` - vcstool list of catkin deps (SSH URLs).

## Build / run (upstream way)

ROS (Jade/14.04 originally) catkin workspace, `vcs-import < dependencies.yaml`, `catkin build`;
GTSAM @ b7c695f + distributed-mapper `feature/logging`; MATLAB (+ Parallel Computing Toolbox,
Statistics, Optimization toolboxes, export_fig). The authors provide intermediate files
(kitti.zip, stata.zip, robotcar_netvlad_feats.zip) so ORB-SLAM2 and NetVLAD need not be run.

## Docker (replication)

`Dockerfile` (root): ROS Melodic / Ubuntu 18.04, catkin workspace (deps pinned to <= 2018-06-01
commits; `gflags_catkin`/`ceres_catkin` replaced by stubs in `docker/catkin_stubs/` that export the
Ubuntu libraries), GTSAM b7c695f, distributed-mapper, GNU Octave 4.2.2 (+ statistics, optim).

MATLAB is replaced by Octave. `docker/octave/` contains
- `compat/` shims for MATLAB-only functions: `pdist2` (with 'Smallest'), `parfeval`/`gcp`/`parpool`/`wait`
  (synchronous futures + measured duration), `save` ('-v7.3' -> Octave binary);
- `overrides/` ported copies of upstream files (each documents its change): `runSimulationAndSave.m`
  (simulated clock instead of real-time pause, headless), `manageAsyncGaussSeidel.m` (future
  "finished" once the simulated clock passes launch + measured DGS duration), `alignTrajs.m` (no
  nested-function handles), `readDecentrStateFromOptG2oFiles.m` (exact int64 key parsing),
  `plotAccuracy.m` (no `yyaxis`);
- `run_dslam.m` - headless driver equivalent to `decentr_sim.m` (minus NetVLAD extraction).

```
docker build --progress=plain -t osrr/uzh-rpg__dslam_open:demo .
docker/fetch_data.sh <data>            # kitti.zip, robotcar feats, KITTI 00 poses+times (~560 MB)
docker run --rm --cpus=3 --name osrr_dslam -e ROS_DOMAIN_ID=368 \
  -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
```
Env: `NUM_ROBOTS` (10), `MIN_DIST_GV` (tau_mdg, 10 m as decentr_sim.m; paper Table I: 0 m),
`MAX_STEPS` (truncate stream), `DATASET=stata` (needs `fetch_data.sh <data> stata`).
Outputs in `<out>/<dataset>_<N>robots_mdgv<X>/`: `plots/{map,data-time,data-robots,accuracy}.png`,
`summary.txt`, `results.mat`, logs; last line `[demo] RESULT: PASS|FAIL`.
Cached preprocessing `.mat` files and the `run_data_*.mat` are written into `<data>/<dataset>/<seq>/dslam/`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/uzh-rpg__dslam_open:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/uzh-rpg__dslam_open:demo osrr/uzh-rpg__dslam_open:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
