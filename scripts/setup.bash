#!/usr/bin/env bash
# Source this file from a new terminal, rather than running it.
export M20_PROJECT_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f "$M20_PROJECT_ROOT/install/local_setup.bash" || ! -x "$M20_PROJECT_ROOT/.venv/bin/python3" ]]; then
  echo "Build v1 and set up its local Python environment first (README.md)." >&2
  return 1 2>/dev/null || exit 1
fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
unset GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
if [[ ${1:-nav} == mapping || ${1:-nav} == all ]]; then
  if [[ ! -f "$M20_PROJECT_ROOT/install-nvblox/nvblox_ros/share/nvblox_ros/package.bash" ]]; then
    echo "Build the local nvblox profile first: bash scripts/build.sh mapping" >&2
    return 1 2>/dev/null || exit 1
  fi
  source "$M20_PROJECT_ROOT/scripts/nvidia_env.bash" || return 1
  source "$M20_PROJECT_ROOT/install-nvblox/local_setup.bash"
fi
source "$M20_PROJECT_ROOT/install/local_setup.bash"
export LD_LIBRARY_PATH="$M20_PROJECT_ROOT/.deps/pangolin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
source "$M20_PROJECT_ROOT/.venv/bin/activate"
