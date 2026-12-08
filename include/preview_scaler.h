#pragma once
#include <stdint.h>
#include <stddef.h>

// 将解码得到的一块 RGB888 像素按最近邻缩放，写入 RGB565 目标图像。
// 写入前检查源图、像素块和目标缓冲区的尺寸，避免越界。
namespace preview_scaler {
inline uint32_t ceilDiv(uint32_t value, uint32_t divisor) {
  return (value + divisor - 1) / divisor;
}
inline bool tile(uint16_t* output, uint16_t stride, uint16_t dw, uint16_t dh,
                 uint16_t sw, uint16_t sh, uint16_t x, uint16_t y,
                 uint16_t w, uint16_t h, const uint8_t* rgb) {
  if (!output || !rgb || !dw || !dh || dw > 240 || dh > 284 || stride < dw ||
      !sw || !sh || sw > 640 || sh > 480 || !w || !h ||
      x >= sw || y >= sh || uint32_t(x) + w > sw || uint32_t(y) + h > sh) return false;
  // 根据源像素块的边界，算出它覆盖的目标行列。右边界和下边界不包含在内。
  const uint32_t left = ceilDiv(uint32_t(x) * dw, sw);
  const uint32_t right = ceilDiv(uint32_t(x + w) * dw, sw);
  const uint32_t top = ceilDiv(uint32_t(y) * dh, sh);
  const uint32_t bottom = ceilDiv(uint32_t(y + h) * dh, sh);
  uint16_t column_offsets[240];
  // 预先算好每个目标列在源像素块里的字节偏移，每一行都可复用。
  for (uint32_t dx = left; dx < right; ++dx) {
    column_offsets[dx - left] = uint16_t((dx * sw / dw - x) * 3);
  }
  for (uint32_t dy = top; dy < bottom; ++dy) {
    const uint32_t sy = dy * sh / dh - y;
    const uint8_t* row = rgb + sy * w * 3;
    for (uint32_t dx = left; dx < right; ++dx) {
      const uint8_t* p = row + column_offsets[dx - left];
      output[dy * stride + dx] = uint16_t((p[0] & 0xf8) << 8) |  // 红色高 5 位
          uint16_t((p[1] & 0xfc) << 3) |  // 绿色高 6 位
          uint16_t(p[2] >> 3);            // 蓝色高 5 位
    }
  }
  return true;
}
}  // namespace preview_scaler
