#!/bin/bash
# Runs a command in the build container with the work root mounted at the same path.
# Usage: ROOT=/abs/path/to/root tools/build/run.sh "catkin build x x_evaluate"
# Layout under ROOT: ws/ (catkin workspace), data/ (bags), results/ (outputs), x_events/, x_evaluate/
ROOT=${ROOT:-/home/user/jpl-x}
exec docker run --rm -v "$ROOT":"$ROOT" -e XVIO_DATASET_DIR="$ROOT/data" -e WS="$ROOT/ws" -w "$ROOT/ws" xevents-noetic \
  bash -lc "source /opt/ros/noetic/setup.bash; $*"
