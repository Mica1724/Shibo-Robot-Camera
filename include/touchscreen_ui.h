#pragma once
#include <stdint.h>

namespace touchscreen_ui {
// 竖屏坐标原点在左上角。预览覆盖整行宽度，可以直接按连续像素块刷新。
constexpr uint16_t kWidth = 240;
constexpr uint16_t kHeight = 284;
constexpr uint16_t kPreviewX = 0;
constexpr uint16_t kPreviewY = 28;
constexpr uint16_t kPreviewWidth = 240;
constexpr uint16_t kPreviewHeight = 192;

// 屏幕任务采集的当前状态，用于绘制顶栏、相机占位信息和白光按钮。
struct State {
  bool cameraReady = false;
  bool lightOn = false;
  bool wifiConnected = false;
  bool touchReady = false;  // 由上层填入，当前界面未绘制触摸状态图标
  bool cameraEnabled = true;
  bool robotConnected = false;
  char ssid[33] = {};
  char ip[16] = {};
  char timeStr[16] = {};
};

enum class Action : uint8_t { None, ToggleLight };

// 绘制到调用者提供的全屏 RGB565 缓冲区。
void render(const State &state, uint16_t *framebuffer);
// 将屏幕坐标转换成界面动作，只有白光按钮产生动作。
Action hitTest(uint16_t x, uint16_t y);
}  // namespace touchscreen_ui
