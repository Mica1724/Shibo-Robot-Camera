#pragma once

#include <stdint.h>

// W183BC011I-14Z 模组由 ST7789P3 屏幕和 CST816D 触摸芯片组成。
// 设备读写由显示任务负责，状态接口可跨核心读取。
namespace touchscreen_driver {
constexpr uint16_t width = 240;
constexpr uint16_t height = 284;

struct TouchPoint {
  bool pressed = false;
  uint16_t x = 0;
  uint16_t y = 0;
  // 手势码、触点数和事件类型来自 CST816D 寄存器。界面按钮按坐标判断。
  uint8_t gesture = 0;
  uint8_t fingers = 0;
  uint8_t event = 0;  // 0 为按下，1 为抬起，2 为持续接触
  // 兼容旧的调试字段。当前 xHigh、yHigh 存坐标低字节，xLow、yLow 留零。
  uint8_t xHigh = 0;
  uint8_t xLow = 0;
  uint8_t yHigh = 0;
  uint8_t yLow = 0;
};

// LCD 采用单向写入。就绪表示初始化流程已走完。
// 触摸初始化通过芯片 ID 和固件寄存器确认通信。
bool beginDisplay();
bool beginTouch();
bool displayReady();
bool touchReady();
void setBacklight(bool on);

// 返回 true 才表示本次采样有效。此时 pressed=false 表示手指已释放。
// 返回 false 时忽略输出。只有有效的释放事件才能让按钮接受下一次按下。
bool readTouch(TouchPoint &out);

// 输入为竖屏原生字节序的 RGB565 像素，矩形必须位于 240×284 的画面内。
// 驱动使用固定大小的栈缓冲区分批转换，再先发高字节。
void writeRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
               const uint16_t *pixels);
void fill(uint16_t color);

uint8_t touchChipId();
uint8_t touchFirmware();
uint32_t touchErrors();
const char *displayError();
const char *touchError();
}  // namespace touchscreen_driver
