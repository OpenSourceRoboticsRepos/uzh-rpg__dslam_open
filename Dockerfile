# OSRR replication image for uzh-rpg/dslam_open
# "Data-Efficient Decentralized Visual SLAM" (Cieslewski, Choudhary, Scaramuzza, ICRA 2018)
#
# Contents:
#   * ROS 1 Melodic (Ubuntu 18.04) catkin workspace with dslam + rpg_common(_ros)
#     and the dependencies of dependencies.yaml (pinned to commits <= 2018-06-01;
#     gflags_catkin/ceres_catkin replaced by stubs exporting the Ubuntu libs).
#     Built executables: verification_request_server, batch_process_verification_request,
#     dataset_to_vo (ORB-SLAM2 VO front end; not used by the demo).
#   * GTSAM @ b7c695f (the commit pinned by distributed-mapper) +
#     distributed-mapper (CogRob, branch feature/logging) -> runDistributedMapper.
#   * GNU Octave 4.2 instead of MATLAB, with a small compatibility overlay
#     (docker/octave/) that shadows a handful of upstream .m files / MATLAB-only builtins.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/uzh-rpg__dslam_open:demo .
#
# Data (not in the image, ~1.0 GB download, no registration):
#   docker/fetch_data.sh <data>      # kitti.zip + robotcar_netvlad_feats.zip (+ KITTI 00 poses/times)
#
# Run the headless KITTI 00 decentralized-SLAM simulation (10 robots, as in the paper):
#   docker run --rm --cpus=3 --name osrr_dslam -e ROS_DOMAIN_ID=368 \
#     -v <data>:/data -v <out>:/out osrr/uzh-rpg__dslam_open:demo
#   -> plots + run_data in <out>, last line "[demo] RESULT: PASS|FAIL"
#   Optional env: NUM_ROBOTS (default 10), MAX_STEPS (default all), DATASET (kitti|stata)

FROM ros:melodic-ros-base-bionic

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# ROS apt key in old images has expired: refresh it.
RUN rm -f /etc/apt/sources.list.d/ros1-latest.list /etc/apt/sources.list.d/ros-latest.list && \
    apt-get update -o Acquire::AllowInsecureRepositories=true || true; \
    apt-get install -y --no-install-recommends curl ca-certificates gnupg && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1-latest.list && \
    apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git autoconf wget unzip python-catkin-tools \
      libboost-all-dev libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler \
      libceres-dev libsuitesparse-dev libeigen3-dev libglew-dev libgl1-mesa-dev freeglut3-dev \
      ros-melodic-cv-bridge ros-melodic-image-transport ros-melodic-tf ros-melodic-tf-conversions \
      ros-melodic-eigen-conversions ros-melodic-pcl-ros ros-melodic-rosbag ros-melodic-cmake-modules \
      octave octave-statistics octave-optim gnuplot-nox fonts-dejavu-core && \
    rm -rf /var/lib/apt/lists/*

ARG JOBS=3

# ---------- GTSAM (commit pinned by distributed-mapper README) ----------
# 2016 sources miss #include <iostream> and boost posix_time with gcc 7 / boost 1.65: force-include them.
RUN git clone https://github.com/borglab/gtsam.git /opt/gtsam_src && cd /opt/gtsam_src && \
    git checkout b7c695fa71efd43b40972eec154df265617fc07d && \
    # boost >= 1.62 forbids binding optional<const T&> to an optional<T> lvalue (later fixed upstream the same way)
    sed -i 's|    variableSlots = computedVariableSlots; // Binds reference, does not copy VariableSlots|    variableSlots = boost::optional<const VariableSlots\&>(*computedVariableSlots);|' gtsam/linear/JacobianFactor.cpp && \
    mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
      -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF -DGTSAM_BUILD_WRAP=OFF \
      -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_DOCS=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
      -DCMAKE_CXX_FLAGS="-w -include iostream -include boost/date_time/posix_time/posix_time.hpp" && \
    make -j${JOBS} install && cd / && rm -rf /opt/gtsam_src/build && ldconfig

# ---------- distributed-mapper (feature/logging branch, as required by the README) ----------
RUN git clone -b feature/logging https://github.com/CogRob/distributed-mapper.git /opt/distributed-mapper && \
    cd /opt/distributed-mapper && git checkout 44c8cbbc29b25e1b4f471fa75610f1512c0cb2a2 && \
    # scripts/checkOutliers.cpp is referenced by CMakeLists.txt but missing on this branch.
    sed -i '/checkOutliers/d' cpp/CMakeLists.txt && \
    mkdir -p cpp/build && cd cpp/build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-w -include iostream -include boost/date_time/posix_time/posix_time.hpp" && \
    make -j${JOBS} runDistributedMapper && ls -la runDistributedMapper

# ---------- catkin workspace ----------
# dependencies.yaml uses git@github.com URLs (SSH keys): rewrite to https.
RUN git config --global url."https://github.com/".insteadOf "git@github.com:"
WORKDIR /ws/src
RUN set -e; clone() { git clone -q https://github.com/$1.git $2 && git -C $2 checkout -q $3; }; \
    clone catkin/catkin_simple   catkin_simple   0e62848b12da76c8cc58a1add42b4f894d1ac21e; \
    clone uzh-rpg/DBoW2          DBoW2           fdf6fd62e11188e8f7dbfe3298a564f0e8757702; \
    clone uzh-rpg/dlib_catkin    dlib_catkin     0e2312e91dd86ddefe2d688586e5e466017d9de4; \
    clone ethz-asl/eigen_catkin  eigen_catkin    d0e4a65fdefa955e61691707ec7059d23b40cfa8; \
    clone ethz-asl/eigen_checks  eigen_checks    22a6247a3df11bc285d43d1a030f4e874a413997; \
    # glog_catkin: 2021 version uses the system libgoogle-glog (the 2018 one builds glog with autotools).
    clone ethz-asl/glog_catkin   glog_catkin     40a9eda; \
    clone ethz-asl/minkindr      minkindr        bc4503c34970a13b7ef06f62505e3333395ce02c; \
    clone ethz-asl/minkindr_ros  minkindr_ros    88e0bd476f82027453f04fdf7c40c7c9a358aa1b; \
    clone uzh-rpg/ORB_SLAM2      ORB_SLAM2       c9f56d9e2eab72c32d781e94fe4a56acba6be4ec; \
    clone uzh-rpg/pangolin_catkin pangolin_catkin 3e0ca0fa721ba7dbde168f1a4e5c7cc774a26bd2; \
    # 2018 protobuf_catkin builds protobuf 2.6.1 from source (autotools, make -j8); the 2021 version
    # can use the system protobuf 3.0 (same wire format, legacy PROTOBUF_CATKIN_GENERATE_CPP kept).
    clone ethz-asl/protobuf_catkin protobuf_catkin 721a6cc; \
    # Era fixes in the third-party clones (never in upstream dslam files):
    # DBoW2 links opencv_nonfree (OpenCV 2.4 PPA) but uses no nonfree API.
    sed -i 's/^target_link_libraries(${PROJECT_NAME} opencv_nonfree)/# (osrr) opencv_nonfree link removed/' DBoW2/CMakeLists.txt; \
    # ... and its SURF demo needs OpenCV 2.4 nonfree: do not build the demo executable.
    sed -i '/demo/d' DBoW2/CMakeLists.txt; \
    # Respect the 3-job limit in ExternalProjects.
    # ExternalProject git download/update fails under catkin build here ("Failed to get the hash
    # for HEAD"): pre-clone DLib/Pangolin at fixed commits and point ExternalProject at them.
    # dlib_catkin pins DLib 330bdc1 (OpenCV 2.4 only: opencv2/legacy); use 12b1002 (2017-12, OpenCV 3 includes).
    clone dorian3d/DLib /opt/ext/DLib 12b1002c8a28e66284853926ea2ab93f84789c4b; \
    clone stevenlovegrove/Pangolin /opt/ext/Pangolin 8b6a6b706d50d4172eeb6d5827f40b2207483cf0; \
    sed -i 's#  GIT_REPOSITORY git@github.com:dorian3d/DLib.git#  SOURCE_DIR /opt/ext/DLib\n  DOWNLOAD_COMMAND ""\n  UPDATE_COMMAND ""#; /GIT_TAG 330bdc10/d' dlib_catkin/CMakeLists.txt; \
    sed -i 's#  GIT_REPOSITORY https://github.com/stevenlovegrove/Pangolin#  SOURCE_DIR /opt/ext/Pangolin\n  DOWNLOAD_COMMAND ""#; /GIT_TAG 8b6a6b70/d' pangolin_catkin/CMakeLists.txt; \
    sed -i 's/make install -j 8/make install -j 3/g' pangolin_catkin/CMakeLists.txt; \
    # ORB-SLAM2 with gcc 7: missing <map> / <unistd.h> (usleep) includes.
    sed -i '1i #include <map>' ORB_SLAM2/orb_slam_2/include/ORB_SLAM2/MapPoint.h; \
    for f in LocalMapping System LoopClosing Tracking Viewer; do sed -i '1i #include <unistd.h>' ORB_SLAM2/orb_slam_2/src/$f.cc; done; \
    # g2o (ORB-SLAM2 Thirdparty) with Eigen 3.3: PermutationMatrix index type must be int (well-known fix).
    sed -i 's/Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, SparseMatrix::Index> PermutationMatrix;/Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> PermutationMatrix;/' ORB_SLAM2/Thirdparty/g2o/include/g2o/solvers/linear_solver_eigen.h; \
    # cv_bridge (Melodic) only exports core/imgproc/imgcodecs; ORB-SLAM2 also needs features2d etc.
    sed -i 's/^cs_install()/target_link_libraries(${PROJECT_NAME} opencv_features2d opencv_calib3d opencv_highgui opencv_imgcodecs opencv_video)\ncs_install()/' ORB_SLAM2/orb_slam_2/CMakeLists.txt; \
    # -march=native would tie the binaries to the build host CPU.
    sed -i 's/ -march=native//' ORB_SLAM2/orb_slam_2/CMakeLists.txt ORB_SLAM2/Thirdparty/g2o/CMakeLists.txt || true
COPY docker/catkin_stubs/gflags_catkin /ws/src/gflags_catkin
COPY docker/catkin_stubs/ceres_catkin  /ws/src/ceres_catkin
COPY dslam           /ws/src/dslam_open/dslam
COPY rpg_common      /ws/src/dslam_open/rpg_common
COPY rpg_common_ros  /ws/src/dslam_open/rpg_common_ros
WORKDIR /ws
# dslam/src/sim_3_solver.cpp uses std::iota without <numeric> (gcc 7): force-include it
# (compiler flag, upstream sources untouched).
RUN source /opt/ros/melodic/setup.bash && \
    catkin config --init --mkdirs --extend /opt/ros/melodic --merge-devel \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DPANGOLIN_USE_VIDEO=OFF -DCMAKE_CXX_FLAGS="-include numeric" && \
    (catkin build -j${JOBS} -p1 --no-status --summarize dslam || (cat logs/*/build.*.log | tail -150; false)) && \
    ls -la devel/lib/dslam/

# ---------- Octave overlay + demo scripts ----------
# ghostscript: needed by Octave's gnuplot toolkit to print PNGs headless.
RUN apt-get update && apt-get install -y --no-install-recommends ghostscript && rm -rf /var/lib/apt/lists/*
COPY docker/octave /opt/dslam_octave
COPY docker/run_demo.sh docker/fetch_data.sh /opt/
RUN chmod +x /opt/run_demo.sh /opt/fetch_data.sh
ENV DM_BIN=/opt/distributed-mapper/cpp/build/runDistributedMapper \
    VRS_BIN=/ws/devel/lib/dslam/verification_request_server \
    DSLAM_MATLAB=/ws/src/dslam_open/dslam/matlab
WORKDIR /out
CMD ["/opt/run_demo.sh"]
