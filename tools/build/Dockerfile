FROM mirror.gcr.io/library/ros:noetic-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-catkin-tools python3-pip python3-venv git cmake build-essential \
      libgoogle-glog-dev libgflags-dev libceres-dev libeigen3-dev libyaml-cpp-dev \
      ros-noetic-cv-bridge ros-noetic-rosbag ros-noetic-image-transport ros-noetic-tf2-msgs libopencv-dev \
      wget unzip && rm -rf /var/lib/apt/lists/*
# easy_profiler (the JPL-internal easy_profiler_catkin wrapper is not public)
COPY easy_profiler /tmp/easy_profiler
RUN cmake -S /tmp/easy_profiler -B /tmp/easy_profiler/build -DCMAKE_BUILD_TYPE=Release -DEASY_PROFILER_NO_GUI=ON -DEASY_PROFILER_NO_SAMPLES=ON \
 && cmake --build /tmp/easy_profiler/build -j4 && cmake --install /tmp/easy_profiler/build && rm -rf /tmp/easy_profiler && ldconfig
# HASTE (vendored in x_events) needs Eigen >= 3.4 (array-based indexing); Noetic ships 3.3.7.
COPY eigen /tmp/eigen
RUN cmake -S /tmp/eigen -B /tmp/eigen/build -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF && cmake --install /tmp/eigen/build && rm -rf /tmp/eigen
# ROS' cmake_modules FindEigen3 always picks /usr/include/eigen3, so replace the system headers with 3.4.
RUN rm -rf /usr/include/eigen3 && cp -r /usr/local/include/eigen3 /usr/include/eigen3
