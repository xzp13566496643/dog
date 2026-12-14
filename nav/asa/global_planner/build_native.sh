#!/usr/bin/env bash
# 单独编译 ASA 搜索库。输入 astar.cpp，输出 astar.so，失败时保留原产物。
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
artifact=$(mktemp ./astar.so.XXXXXX)
trap 'rm -f "$artifact"' EXIT
g++ -O3 -std=c++17 -Wall -Wextra -shared -fPIC astar.cpp -o "$artifact"
mv -f "$artifact" astar.so
