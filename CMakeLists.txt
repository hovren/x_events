#################################################################################
# User build settings

set(DUAL_THREAD true) # Set true to process image and inertial data on different
		      # threads
set(VERBOSE true) # Set false to disable all publishing and standard output
				  # stream, except pose at update rate. That will improve runtime.
set(TIMING false) # Set true to enable timers
set(PROFILING false)  # Set true to disable compiler flags which are not
		      # compatible with Callgrind profiling tool.
set(UNIT_TESTS false) # Set true to enable unit tests

#################################################################################

cmake_minimum_required(VERSION 2.8.3)
cmake_policy(SET CMP0048 NEW)  # avoids CMAKE_PROJECT_VERSION warning
project(x)

# Fork extension: build either as a catkin package (ROS, default when catkin is found, as upstream) or as a plain
# CMake library with install/export (no ROS): cmake -S . -B build -DX_USE_CATKIN=OFF. See README.md.
# Default: catkin mode when invoked by catkin_tools / catkin_make (they pass CATKIN_DEVEL_PREFIX), else plain CMake.
if(DEFINED CATKIN_DEVEL_PREFIX)
  set(X_USE_CATKIN_DEFAULT ON)
else()
  set(X_USE_CATKIN_DEFAULT OFF)
endif()
option(X_USE_CATKIN "Build as a catkin package (ROS). OFF: plain CMake library" ${X_USE_CATKIN_DEFAULT})
option(X_BUILD_EXAMPLES "Plain CMake only: build the ROS-free examples in examples/" ON)
# Fork extension: the original HASTE trackers are wrapped in src/x/haste/haste_track_manager.cpp (the only file that
# includes HASTE headers). OFF: libx contains no HASTE code; inject a tracker (HasteTracker::setTrackManager).
option(X_WITH_ORIGINAL_HASTE "Build the wrapper around the original HASTE trackers (default tracker of HASTEVIO)" ON)
set(X_ORIGINAL_HASTE_SOURCE "vendored" CACHE STRING
    "HASTE wrapped by X_WITH_ORIGINAL_HASTE: vendored (include/x/haste/{core,tracking,types}) or upstream (X_HASTE_UPSTREAM_DIR)")
set_property(CACHE X_ORIGINAL_HASTE_SOURCE PROPERTY STRINGS vendored upstream)
set(X_HASTE_UPSTREAM_DIR "" CACHE PATH "Checkout of github.com/ialzugaray/haste (for X_ORIGINAL_HASTE_SOURCE=upstream)")
if(NOT X_USE_CATKIN)
  # modern policies (e.g. CMP0022: export the link interface as usage requirements) for the plain library build;
  # the catkin build keeps the upstream behaviour
  cmake_minimum_required(VERSION 3.16)
  cmake_policy(VERSION 3.16)
endif()

set(CMAKE_BUILD_TYPE Release)

# Set definitions
if(DUAL_THREAD)
  add_definitions(-DDUAL_THREAD)
endif()
if(VERBOSE)
  add_definitions(-DVERBOSE)
endif()
if(TIMING)
  add_definitions(-DTIMING)
endif()
if(UNIT_TESTS)
  add_definitions(-DRUN_UNIT_TESTS)
endif()
if (CMAKE_BUILD_TYPE MATCHES Debug)
  add_definitions(-DDEBUG -DDEBUGMSF)
elseif (CMAKE_BUILD_TYPE MATCHES RelWithDebInfo)
  # Enable asserts
  add_definitions(-UNDEBUG)
endif()
add_definitions(-D_LINUX -D_REENTRANT)

# Eigen plugin
add_definitions(-DEIGEN_MATRIXBASE_PLUGIN=<x/common/eigen_matrix_base_plugin.h>)

# Look for OpenCV >= 3.3.1
find_package(OpenCV 4 QUIET)
if(NOT ${OpenCV_FOUND})
  find_package(OpenCV 3.3.1 QUIET)
  if(NOT ${OpenCV_FOUND})
    # OpenCV: fallback to opencv3_catkin ros package
    find_package(opencv3_catkin QUIET)
    if(opencv3_catkin_FOUND)
      message("OpenCV3_catkin detected")
      set(OPENCV_PACKAGE "opencv3_catkin")
      set(OpenCV_INCLUDE_DIRS "")
      set(OpenCV_LIBRARIES "")
    else()
      message(FATAL_ERROR "No OpenCV >= 3.3.1 or 4 detected.")
    endif()
  endif()
endif()

if(X_USE_CATKIN)
find_package(catkin REQUIRED COMPONENTS
  cmake_modules
  ${OPENCV_PACKAGE}
  ceres_catkin
  eigen_catkin
  glog_catkin
)

find_package(Eigen3 REQUIRED)
#message("Eigen version: ${Eigen3_VERSION}")
find_package(easy_profiler_catkin REQUIRED)
else()
  # plain CMake dependencies (fork extension)
  find_package(Eigen3 3.4 REQUIRED NO_MODULE)   # >= 3.4 needed by the vendored HASTE (array indexing)
  find_package(easy_profiler REQUIRED)
  # glog: CMake config if available, else pkg-config
  find_package(glog CONFIG QUIET)
  if(NOT TARGET glog::glog)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GLOG REQUIRED IMPORTED_TARGET libglog)
  endif()
  # Ceres headers are included through include/x/eklt/types.h; the library is only used by the EKLT optimizer.
  # CeresConfig.cmake may reject Eigen 3.4 if Ceres was built against an older Eigen, so fall back to a plain lookup.
  find_package(Ceres QUIET)
  if(NOT TARGET Ceres::ceres AND NOT TARGET ceres)
    find_path(X_CERES_INCLUDE_DIR ceres/ceres.h REQUIRED)
    find_library(X_CERES_LIBRARY ceres REQUIRED)
  endif()
endif()


# Set build flags, depending on the architecture
set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -Wall")

if (CMAKE_BUILD_TYPE MATCHES Debug)
  set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O0")
endif()

if (CMAKE_BUILD_TYPE MATCHES Release)

  set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

  if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64") # tested on Jetson TX2
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv8-a+crypto -mcpu=cortex-a57+crypto -flto -ffast-math -fvect-cost-model=unlimited")
  #elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch32") # uncomment with correct check for Snapdragon Flight Pro
  #  set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv7-a -mfpu=neon-vfpv4 -mfloat-abi=softfp -flto -ffast-math -fvect-cost-model=unlimited")
  endif()
  
  if (${PROFILING} MATCHES false)
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -funsafe-loop-optimizations -fsee -funroll-loops -fno-math-errno -funsafe-math-optimizations -ffinite-math-only -fno-signed-zeros")
  endif()

endif()

# build with catkin build x --cmake-args -DMY_DEBUG=1
if (MY_DEBUG)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -Og")
endif()

## For debugging memory leaks
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -Og -fno-omit-frame-pointer -fsanitize=address") # REMOVE ME LATER
#set(CMAKE_LINKER_FLAGS "${CMAKE_LINKER_FLAGS} -g -Og -fno-omit-frame-pointer -fsanitize=address") # REMOVE ME LATER

if(X_USE_CATKIN)
# For downstream packages in catkin
set(EIGEN3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
set(EIGEN3_LIBRARIES ${EIGEN3_LIBRARIES})

# Configure this package
catkin_package(
  DEPENDS EIGEN3
  INCLUDE_DIRS include ${EIGEN3_INCLUDE_DIR} ${ceres_catkin_INCLUDE_DIRS} ${glog_catkin_INCLUDE_DIRS}
  LIBRARIES x
)

## Package internal and additional locations of header files
## Separating the projects include directory from {catkin_INCLUDE_DIRS}
## allows to tag that with SYSTEM, which disables GCC warnings for
## these (all the ros header, opencv, ..)
include_directories (include)

include_directories (SYSTEM
  ${OpenCV_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${easy_profiler_catkin_INCLUDE_DIRS}
  ${glog_catkin_INCLUDE_DIRS}
)
endif()

set (SOURCE
  src/x/ekf/ekf.cpp
  src/x/ekf/propagator.cpp
  src/x/ekf/state.cpp
  src/x/ekf/state_buffer.cpp
  src/x/ekf/updater.cpp
  src/x/vio/vio.cpp
  src/x/vio/vio_updater.cpp
  src/x/vio/state_manager.cpp
  src/x/vio/track_manager.cpp
  src/x/vio/msckf_update.cpp
  src/x/vio/msckf_slam_update.cpp
  src/x/vio/slam_update.cpp
  src/x/vio/range_update.cpp
  src/x/vio/solar_update.cpp
  src/x/vio/tools.cpp
  src/x/vision/utils.cpp
  src/x/vision/camera.cpp
  src/x/vision/feature.cpp
  src/x/vision/tiled_image.cpp
  src/x/vision/timing.cpp
  src/x/vision/tracker.cpp
  src/x/vision/triangulation.cpp
  src/x/eklt/optimizer.cpp
  src/x/eklt/eklt_tracker.cpp
  src/x/eklt/async_feature_interpolator.cpp
  src/x/eklt/viewer.cpp
  src/x/eklt/eklt_vio_updater.cpp
  src/x/eklt/eklt_vio.cpp
  src/x/eklt/types.cpp
  src/x/eklt/utils.cpp
  src/x/events/e_vio.cpp
  src/x/events/event_accumulator.cpp
  src/x/eklt/async_feature_tracker.cpp
  src/x/haste/haste_tracker.cpp
  src/x/haste/haste_vio.cpp
  src/x/haste/event_feature_detector.cpp
  src/x/haste/efast_detector.cpp
)

if(X_WITH_ORIGINAL_HASTE)
  list(APPEND SOURCE src/x/haste/haste_track_manager.cpp)
  if(X_ORIGINAL_HASTE_SOURCE STREQUAL "upstream")
    if(NOT EXISTS "${X_HASTE_UPSTREAM_DIR}/include/haste/tracking/hypothesis_tracker.hpp")
      message(FATAL_ERROR "X_ORIGINAL_HASTE_SOURCE=upstream needs X_HASTE_UPSTREAM_DIR (checkout of ialzugaray/haste)")
    endif()
    # only the wrapper sees the upstream headers
    set_source_files_properties(src/x/haste/haste_track_manager.cpp PROPERTIES
      COMPILE_DEFINITIONS X_HASTE_UPSTREAM=1
      INCLUDE_DIRECTORIES "${X_HASTE_UPSTREAM_DIR}/include")
  elseif(NOT X_ORIGINAL_HASTE_SOURCE STREQUAL "vendored")
    message(FATAL_ERROR "X_ORIGINAL_HASTE_SOURCE must be vendored or upstream")
  endif()
  message(STATUS "x: original HASTE tracker: ${X_ORIGINAL_HASTE_SOURCE}")
else()
  message(STATUS "x: built without the original HASTE tracker")
endif()

add_library (x ${SOURCE})

if(X_WITH_ORIGINAL_HASTE)
  target_compile_definitions(x PUBLIC X_WITH_ORIGINAL_HASTE=1)
else()
  target_compile_definitions(x PUBLIC X_WITH_ORIGINAL_HASTE=0)
endif()

target_compile_definitions(x PUBLIC -DUSING_EASY_PROFILER)

if(X_USE_CATKIN)
# Additional libraries to link against
target_link_libraries(x
  ${OpenCV_LIBRARIES}
  ${catkin_LIBRARIES}
  ${easy_profiler_catkin_LIBRARIES}
)
else()
  # ---------------------------------------------------------------------------------------------------------------
  # Plain CMake library (fork extension): usage requirements, install and export as x::x
  include(GNUInstallDirs)
  add_library(x::x ALIAS x)
  set_target_properties(x PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_compile_features(x PUBLIC cxx_std_17)
  target_include_directories(x PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>)
  # the Eigen plugin changes Eigen's MatrixBase, so every consumer must compile with it
  target_compile_definitions(x PUBLIC "EIGEN_MATRIXBASE_PLUGIN=<x/common/eigen_matrix_base_plugin.h>")
  if(TARGET glog::glog)
    set(X_GLOG glog::glog)
  else()
    set(X_GLOG PkgConfig::GLOG)
  endif()
  if(TARGET Ceres::ceres)
    set(X_CERES Ceres::ceres)
  elseif(TARGET ceres)
    set(X_CERES ceres)
  else()
    target_include_directories(x PUBLIC $<BUILD_INTERFACE:${X_CERES_INCLUDE_DIR}>)
    set(X_CERES $<BUILD_INTERFACE:${X_CERES_LIBRARY}>)   # re-attached for installs in xConfig.cmake
  endif()
  set(X_CERES_MODE ${X_CERES})
  target_link_libraries(x PUBLIC ${OpenCV_LIBRARIES} Eigen3::Eigen easy_profiler ${X_GLOG} ${X_CERES})

  install(TARGETS x EXPORT xTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  if(X_WITH_ORIGINAL_HASTE)
    install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  else()
    # no HASTE headers without the original HASTE (avoids clashes with your own haste:: headers)
    install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
      REGEX "x/haste/(core|tracking|types)$" EXCLUDE
      REGEX "x/haste/(haste_track_manager|types)\\.h$" EXCLUDE)
  endif()
  install(EXPORT xTargets NAMESPACE x:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/x)
  configure_file(cmake/xConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/xConfig.cmake @ONLY)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/xConfig.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/x)

  if(X_BUILD_EXAMPLES)
    add_subdirectory(examples)
  endif()
endif()
