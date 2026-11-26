#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

source_dir="$PWD/src/contact-control-franka"
build_dir="$PWD/build/contact-control-franka"
franka_dir="$PWD/install/libfranka/lib/cmake/Franka"

if [[ ! -f "$source_dir/CMakeLists.txt" ]]; then
  printf '%s\n' 'Initialize the hardware submodule with: git submodule update --init -- src/contact-control-franka' >&2
  exit 1
fi

if [[ ! -f "$franka_dir/FrankaConfig.cmake" ]] ||
   ! grep -Fxsq 'set(PACKAGE_VERSION "0.18.2")' "$franka_dir/FrankaConfigVersion.cmake"; then
  printf '%s\n' 'The workspace must contain libfranka 0.18.2. Run ./scripts/build.sh first.' >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
cmake -S "$source_dir" -B "$build_dir" \
  -DFranka_DIR:PATH="$franka_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --parallel 2
