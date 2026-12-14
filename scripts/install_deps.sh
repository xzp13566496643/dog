#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH CPATH LIBRARY_PATH
export PATH=/usr/local/bin:/usr/bin:/bin PYTHONNOUSERSITE=1
if [[ $(uname -m) != x86_64 ]] || [[ ! -r /opt/ros/humble/setup.bash ]]; then
  echo "Install Ubuntu 22.04 x86_64 and ROS 2 Humble first." >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
profile=${1:-nav}
case "$profile" in nav|mapping|all) ;; *) echo "Usage: $0 [nav|mapping|all]" >&2; exit 2 ;; esac
case "${2:-}" in ""|--check) ;; *) echo "Usage: $0 [nav|mapping|all] [--check]" >&2; exit 2 ;; esac
base=(
  cmake g++-11 unzip pkg-config python3-colcon-common-extensions python3.10-venv python3-pip
  libopencv-dev libpcl-dev pcl-tools libyaml-cpp-dev libepoxy-dev libgflags-dev
  libgoogle-glog-dev libtbb-dev libgl1-mesa-dev libegl1-mesa-dev libglew-dev libeigen3-dev
  libx11-dev libwayland-dev libxkbcommon-dev wayland-protocols qtbase5-dev
  libxtensor-dev libxsimd-dev libomp-dev libbenchmark-dev
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-control
  ros-humble-ros2-controllers ros-humble-xacro ros-humble-robot-state-publisher
  ros-humble-rviz2 ros-humble-rviz-common ros-humble-pcl-conversions
  ros-humble-cv-bridge ros-humble-message-filters
  ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins ros-humble-rosidl-default-generators
  ros-humble-rmw-fastrtps-cpp ros-humble-tf2-geometry-msgs ros-humble-tf2-sensor-msgs
  ros-humble-tf2-eigen ros-humble-laser-geometry ros-humble-map-msgs ros-humble-angles
  ros-humble-diagnostic-updater ros-humble-bondcpp ros-humble-geographic-msgs
)
if [[ $profile != nav ]]; then
  base+=(ros-humble-ament-cmake-auto ros-humble-libstatistics-collector
      ros-humble-magic-enum ros-humble-rviz-ogre-vendor
      ros-humble-rosidl-typesupport-introspection-cpp libsqlite3-dev)
fi
missing=()
for package in "${base[@]}"; do
  if [[ $package == ros-humble-magic-enum && -d .deps/ros-root/opt/ros/humble/share/magic_enum ]]; then continue; fi
  if [[ $(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true) != 'install ok installed' ]]; then
    missing+=("$package")
  fi
done
if [[ ${2:-} == --check ]]; then
  if (( ${#missing[@]} )); then printf 'Missing: %s\n' "${missing[@]}" >&2; exit 1; fi
  exit 0
fi
if (( ${#missing[@]} )); then
  sudo apt-get update
  sudo apt-get install -y "${missing[@]}"
fi
if [[ $profile != nav ]]; then
  export M20_PROJECT_ROOT="$root"
  source "$root/scripts/nvidia_env.bash"
fi
/usr/bin/python3 -m venv --system-site-packages "$root/.venv"
"$root/.venv/bin/python" -m pip install -r scripts/requirements.txt
