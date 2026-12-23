#!/bin/bash
# Run a CoppeliaSim scene without a window, and check it with check_scene.py.
# This is for the image murilomarinho/coppeliasim, which only works on amd64.
#
# Usage: check_scene.sh <scene file> <robot> <number of joints> [object ...]
set -e

scene=$(realpath "$1")
shift
check=$(realpath "$(dirname "$0")")/check_scene.py

source /opt/ros/jazzy/setup.bash
cd "$COPPELIASIM_PATH"
# Without a window, CoppeliaSim reads commands from its input, and quits when that ends
xvfb-run --auto-servernum ./coppeliaSim.sh -h -s0 "$scene" > /tmp/coppeliasim.log 2>&1 < <(sleep infinity) &

if ! python3 "$check" "$@"; then
  echo "=== Output of CoppeliaSim"
  cat /tmp/coppeliasim.log
  exit 1
fi
# A script with an error can be in a scene that moves
if grep -iE "error|traceback" /tmp/coppeliasim.log; then
  echo "FAILED: there are errors in the output of CoppeliaSim"
  exit 1
fi
