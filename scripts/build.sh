#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
# Bound parallelism to avoid disrupting other research/AI services.
export CMAKE_BUILD_PARALLEL_LEVEL=2
mkdir -p evidence
colcon build --symlink-install --parallel-workers 2 \
  --packages-ignore franka_mobile franka_mobile_sensors franka_desk_api \
  --packages-select $(cat config/build-packages.txt) fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
  2>&1 | tee evidence/build.txt
