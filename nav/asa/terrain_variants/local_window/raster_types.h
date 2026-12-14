// 声明原生栅格化记录及地面区间的共享数据布局，供多个 C++ 实现和绑定使用。

#pragma once
#include <cstdint>

struct Record {
  int32_t ix, iy, support, reserved;
  double lo, hi;
  double xyz[24];
};

struct SpanRecord {
  int32_t ix, iy;
  int64_t lo, hi, ceiling;
  int32_t slope_ok, walkable;
};
