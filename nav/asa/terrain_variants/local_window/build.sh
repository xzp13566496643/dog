#!/usr/bin/env bash
# 手动构建地形处理用的 raster.so，供 Python 原生绑定加载。
set -euo pipefail
cd -- "$(dirname -- "$0")"
# Match the reference arithmetic on ARM as well as x86; no fused boundary
# rounding differences at triangle/grid-plane intersections.
temporary="raster.so.tmp.$$"
trap 'rm -f -- "$temporary"' EXIT
g++ -O3 -fopenmp -ffp-contract=off -std=c++17 -Wall -Wextra -shared -fPIC raster.cpp native_bvh.cpp native_nav.cpp stair_filter.cpp -o "$temporary"
mv -f -- "$temporary" raster.so
