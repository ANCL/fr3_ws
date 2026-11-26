#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
# Keep the Gazebo model and state interfaces from Franka ROS 2 3.6.1.
# Build the compatibility patch from a generated copy of the pinned source.
franka_ros2_patch=config/franka_ros2-libfranka-0.18.2.patch
franka_ros2_source=build/franka_ros2-libfranka-0182
franka_ros2_revision=$(git -C src/franka_ros2 rev-parse HEAD)
franka_ros2_patch_id=$(git hash-object "$franka_ros2_patch")
franka_ros2_source_id="$franka_ros2_revision $franka_ros2_patch_id"
if [[ ! -f "$franka_ros2_source/.source-id" || $(<"$franka_ros2_source/.source-id") != "$franka_ros2_source_id" ]]; then
  rm -rf -- "$franka_ros2_source"
  mkdir -p "$franka_ros2_source"
  git -C src/franka_ros2 archive "$franka_ros2_revision" | tar -x -C "$franka_ros2_source"
  git apply --directory="$franka_ros2_source" "$franka_ros2_patch"
  printf '%s\n' "$franka_ros2_source_id" > "$franka_ros2_source/.source-id"
fi
# Bound parallelism to avoid disrupting other research/AI services.
export CMAKE_BUILD_PARALLEL_LEVEL=2
mkdir -p evidence
colcon build --symlink-install --parallel-workers 2 \
  --base-paths "$franka_ros2_source" src/{fr3_hmfc,franka_description,gz_ros2_control,libfranka,ros2_control} \
  --packages-ignore franka_mobile franka_mobile_sensors franka_desk_api \
  --packages-select $(cat config/build-packages.txt) fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
  2>&1 | tee evidence/build.txt
