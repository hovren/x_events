# Experimental ROS/catkin-free build of the x library (fork extension, see README.md "Using x without ROS").
# Builds the same sources and compile definitions as ../../CMakeLists.txt, using plain find_package().
#   cmake -S tools/standalone -B build-standalone -DCMAKE_BUILD_TYPE=Release && cmake --build build-standalone -j
cmake_minimum_required(VERSION 3.16)
project(x_standalone CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(X_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

find_package(OpenCV REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(easy_profiler REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLOG REQUIRED libglog)
# Ceres is only needed by the EKLT optimizer (src/x/eklt/optimizer.cpp); linked directly (see tools/build notes)
find_path(CERES_INCLUDE_DIR ceres/ceres.h REQUIRED)
find_library(CERES_LIBRARY ceres REQUIRED)

file(GLOB_RECURSE X_SOURCES ${X_ROOT}/src/x/*.cpp)

add_library(x ${X_SOURCES})
target_include_directories(x PUBLIC ${X_ROOT}/include ${OpenCV_INCLUDE_DIRS} ${GLOG_INCLUDE_DIRS} ${CERES_INCLUDE_DIR})
target_compile_definitions(x PUBLIC USING_EASY_PROFILER DUAL_THREAD VERBOSE _LINUX _REENTRANT
  "EIGEN_MATRIXBASE_PLUGIN=<x/common/eigen_matrix_base_plugin.h>")
target_compile_options(x PRIVATE -O3 -Wall)
target_link_libraries(x PUBLIC ${OpenCV_LIBS} Eigen3::Eigen easy_profiler ${GLOG_LIBRARIES} ${CERES_LIBRARY})

# Minimal ROS-free driver: feeds synthetic IMU and events into HASTEVIO through the public library API.
add_executable(haste_api_smoke_test haste_api_smoke_test.cpp)
find_package(yaml-cpp REQUIRED)
target_link_libraries(haste_api_smoke_test x yaml-cpp)
