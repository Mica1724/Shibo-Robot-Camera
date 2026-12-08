#pragma once

#include <cstddef>
#include <cstdint>

namespace fast_jpeg_preview {

// 同步解码成紧密排列的 RGB565。调用者在同一时间只调用一次，
// 提供 16 字节对齐、可放下 width × height 个像素的缓冲区。
// 宽和高必须是 8 的正整数倍。成功后才显示输出画面。
bool decode(const uint8_t* jpeg, size_t length, uint16_t* output,
            uint16_t width, uint16_t height);

}  // namespace fast_jpeg_preview
