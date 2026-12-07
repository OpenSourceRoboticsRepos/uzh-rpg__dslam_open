# OSRR replication stub: use system libceres-dev (1.13 on Ubuntu 18.04)
# instead of downloading and building ceres-solver.
cmake_minimum_required(VERSION 2.8.3)
project(ceres_catkin)
find_package(catkin_simple REQUIRED)
catkin_simple()
find_library(CERES_LIB ceres REQUIRED)
find_path(CERES_INC ceres/ceres.h)
cs_export(INCLUDE_DIRS ${CERES_INC} LIBRARIES ${CERES_LIB})
