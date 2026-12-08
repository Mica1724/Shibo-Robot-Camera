#pragma once
#include <stdint.h>

// XINGLIGHT XL-3528RGBW-2812B 的串行帧使用 24 位，依次传输 G、R、B 三个分量。
namespace light_driver {
bool begin();
bool white(uint8_t level);
// 供上层查询 RMT 就绪状态、成功和失败次数，以及上次写入的亮度。
struct Stats {
  bool ready;
  uint32_t sent;
  uint32_t errors;
  int level;
};
Stats stats();
} // namespace light_driver

