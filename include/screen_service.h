#pragma once
#include <Arduino.h>

namespace screen_service {
// 屏幕层通过回调取得灯光状态，并由主程序调用相同的外设开关逻辑。
struct Callbacks {
  bool (*lightOn)();
  void (*toggleLight)();
  void (*toggleCamera)();
};
void begin(const Callbacks& callbacks);
// 预览统计中，各个 Us 字段的单位为微秒。
struct PreviewStats {
  uint32_t frames;
  uint32_t acquireUs;
  uint32_t decodeUs;
  uint32_t writeUs;
  uint32_t touchUs;
  bool fastDecoder;
};
PreviewStats previewStats();
String statusJson();
}  // namespace screen_service
