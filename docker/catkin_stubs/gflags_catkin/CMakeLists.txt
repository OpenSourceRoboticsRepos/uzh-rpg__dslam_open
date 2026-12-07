# OSRR replication stub: use system libgflags-dev (same lib glog links against).
cmake_minimum_required(VERSION 2.8.3)
project(gflags_catkin)
find_package(catkin_simple REQUIRED)
catkin_simple()
find_library(GFLAGS_LIB gflags REQUIRED)
find_path(GFLAGS_INC gflags/gflags.h)
cs_export(INCLUDE_DIRS ${GFLAGS_INC} LIBRARIES ${GFLAGS_LIB})
