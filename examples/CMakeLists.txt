# ROS-free examples for the x library (fork extension, see README.md "Using x as a library").
# Built as part of the plain-CMake build of x (X_USE_CATKIN=OFF, X_BUILD_EXAMPLES=ON), or standalone against an
# installed x:  cmake -S examples -B build-examples -DCMAKE_PREFIX_PATH=<x install prefix>
cmake_minimum_required(VERSION 3.16)
if(NOT TARGET x::x)
  project(x_examples CXX)
  find_package(x REQUIRED)
endif()
find_package(yaml-cpp REQUIRED)

# ROS-free dataset driver (Event-Camera-Dataset text format), writes pose.csv / gt.csv like x_evaluate
add_executable(run_dataset run_dataset.cpp)
target_link_libraries(run_dataset PRIVATE x::x yaml-cpp)

# minimal API test with a synthetic event stream
add_executable(haste_api_smoke_test haste_api_smoke_test.cpp)
target_link_libraries(haste_api_smoke_test PRIVATE x::x yaml-cpp)
