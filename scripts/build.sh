#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
export M20_PROJECT_ROOT="$root"
# Isolate from other ROS workspaces and Python environments.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH CPATH LIBRARY_PATH
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/humble/setup.bash
jobs=${M20_BUILD_JOBS:-2}
if [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then echo "M20_BUILD_JOBS must be positive" >&2; exit 2; fi
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs" MAKEFLAGS="-j$jobs"
case "${1:-all}" in
  all|nav)
    pangolin="$root/slam/lightning_lm/thirdparty"
    unzip -DD -nq "$pangolin/Pangolin-0.9.3.zip" -d "$pangolin"
    cmake -S "$pangolin/Pangolin-0.9.3" -B build-pangolin \
      -DCMAKE_INSTALL_PREFIX="$root/.deps/pangolin" -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
      -DBUILD_PANGOLIN_LIBOPENEXR=OFF
    cmake --build build-pangolin --parallel "$jobs"
    cmake --install build-pangolin
    export CMAKE_PREFIX_PATH="$root/.deps/pangolin${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    colcon build --executor sequential \
      --base-paths control description gazebo bringup nav slam/lightning_lm slam/m20_mapping \
      --allow-overriding nav2_common nav2_controller nav2_core nav2_costmap_2d \
        nav2_lifecycle_manager nav2_mppi_controller nav2_msgs nav2_util nav2_voxel_grid nav_2d_msgs nav_2d_utils \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
    ;;
  mapping) ;;
  *) printf 'Usage: %s [nav|mapping|all]\n' "$0" >&2; exit 2 ;;
esac
if [[ ${1:-all} != nav ]]; then
  source "$root/scripts/nvidia_env.bash"
  # nvblox enables C late for SQLite. Keep CMake from finding Conda's cc
  # inside the CUDA prefix and mixing its sysroot into the host linker.
  export CC=/usr/bin/gcc-11 CXX=/usr/bin/g++-11
  arch=${M20_CUDA_ARCHITECTURES:-}
  if [[ -z "$arch" ]] && command -v nvidia-smi >/dev/null; then
    arch=$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader | tr -d '.' | sort -u | paste -sd ';' -)
  fi
  if [[ -z "$arch" ]]; then echo "Set M20_CUDA_ARCHITECTURES for the target GPU." >&2; exit 2; fi
  colcon --log-base log-nvblox build --executor sequential --base-paths slam/nvblox \
    --packages-up-to nvblox_ros --build-base build-nvblox --install-base install-nvblox \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      "-DCMAKE_CUDA_ARCHITECTURES=$arch" -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-11 \
      "-DFETCHCONTENT_SOURCE_DIR_EXT_SQLITE3=$root/slam/nvblox/third_party/sqlite3" \
      "-DFETCHCONTENT_SOURCE_DIR_EXT_STDGPU=$root/slam/nvblox/third_party/stdgpu" \
      -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
fi
