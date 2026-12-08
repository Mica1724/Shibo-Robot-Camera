#include "fast_jpeg_preview.h"

#include <climits>
#include <esp_jpeg_dec.h>

namespace fast_jpeg_preview {
namespace {

jpeg_dec_handle_t decoder = nullptr;
uint16_t decoderWidth = 0;
uint16_t decoderHeight = 0;

void closeDecoder() {
  if (decoder) jpeg_dec_close(decoder);
  decoder = nullptr;
}

bool configureDecoder(uint16_t width, uint16_t height) {
  // 预览大小相同时复用解码器，避免每一帧都重新分配资源。
  if (decoder && decoderWidth == width && decoderHeight == height) return true;
  closeDecoder();
  jpeg_dec_config_t config{};
  // 输出使用小端 RGB565，缩放到目标宽高，保持原画面方向。
  config.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
  config.scale.width = width;
  config.scale.height = height;
  config.rotate = JPEG_ROTATE_0D;
  if (jpeg_dec_open(&config, &decoder) != JPEG_ERR_OK || !decoder) {
    closeDecoder();
    return false;
  }
  decoderWidth = width;
  decoderHeight = height;
  return true;
}

}  // namespace

bool decode(const uint8_t* jpeg, size_t length, uint16_t* output,
            uint16_t width, uint16_t height) {
  // 先检查 JPEG 起始标记、输出地址对齐和库支持的缩放尺寸。
  if (!jpeg || length < 4 || length > INT_MAX || jpeg[0] != 0xff || jpeg[1] != 0xd8 ||
      !output || (reinterpret_cast<uintptr_t>(output) & 15U) ||
      !width || !height || width > 640 || height > 480 || (width % 8) || (height % 8)) {
    return false;
  }
  if (!configureDecoder(width, height)) return false;

  jpeg_dec_io_t io{};
  io.inbuf = const_cast<uint8_t*>(jpeg);  // 库接口以可写指针接收原 JPEG 缓冲区。
  io.inbuf_len = static_cast<int>(length);
  jpeg_dec_header_info_t info{};
  const int outputBytes = static_cast<int>(width) * height * sizeof(uint16_t);
  int requiredBytes = 0;
  // 解析头部后核对实际输出大小，再让库写入调用者的缓冲区。
  if (jpeg_dec_parse_header(decoder, &io, &info) != JPEG_ERR_OK ||
      jpeg_dec_get_outbuf_len(decoder, &requiredBytes) != JPEG_ERR_OK ||
      requiredBytes != outputBytes) {
    closeDecoder();
    return false;
  }
  io.outbuf = reinterpret_cast<uint8_t*>(output);
  if (jpeg_dec_process(decoder, &io) != JPEG_ERR_OK) {
    // 当前帧失败后丢弃解码器状态，下次可重新初始化。
    closeDecoder();
    return false;
  }
  return true;
}

}  // namespace fast_jpeg_preview
