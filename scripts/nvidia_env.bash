# Sourced by build.sh/setup.bash only for the mapping profile.
m20_cuda=${M20_CUDA_ROOT:-$M20_PROJECT_ROOT/.deps/cuda-12.6}
m20_vpi=${M20_VPI_ROOT:-$M20_PROJECT_ROOT/.deps/vpi3-root/opt/nvidia/vpi3}
m20_vpi_arch=$(uname -m)-linux-gnu
[[ -x "$m20_cuda/bin/nvcc" ]] || m20_cuda=${M20_CUDA_ROOT:-/usr/local/cuda-12.6}
[[ -d "$m20_vpi/include" ]] || m20_vpi=${M20_VPI_ROOT:-/opt/nvidia/vpi3}
if [[ ! -x "$m20_cuda/bin/nvcc" || ! -d "$m20_vpi/include" ]]; then
  echo "Mapping requires CUDA 12.6 and VPI 3 development files. See README.md." >&2
  return 1
fi
m20_cuda_target="$m20_cuda/targets/$(uname -m)-linux"
m20_nvtx=
for m20_include in "${M20_NVTX_INCLUDE:-}" "$m20_cuda_target/include" "$m20_cuda/include" \
    "$m20_cuda"/nsight-compute-*/host/target-linux-x64/nvtx/include /usr/include; do
  if [[ -n "$m20_include" && -f "$m20_include/nvtx3/nvToolsExt.h" ]]; then
    m20_nvtx=$m20_include
    break
  fi
done
export CUDAToolkit_ROOT="$m20_cuda" CUDA_TOOLKIT_ROOT_DIR="$m20_cuda"
export CUDACXX="$m20_cuda/bin/nvcc" CUDAHOSTCXX=/usr/bin/g++-11
export PATH="$PATH:$m20_cuda/bin"
export CMAKE_PREFIX_PATH="$m20_vpi${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
if [[ -d "$M20_PROJECT_ROOT/.deps/ros-root/opt/ros/humble" ]]; then
  export CMAKE_PREFIX_PATH="$M20_PROJECT_ROOT/.deps/ros-root/opt/ros/humble:$CMAKE_PREFIX_PATH"
fi
export CPATH="$m20_vpi/include:$m20_cuda_target/include${m20_nvtx:+:$m20_nvtx}${CPATH:+:$CPATH}"
export LIBRARY_PATH="$m20_cuda_target/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
export LD_LIBRARY_PATH="$m20_vpi/lib/$m20_vpi_arch:$m20_cuda_target/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
