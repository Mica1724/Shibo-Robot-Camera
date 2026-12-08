#pragma once
#include <Arduino.h>
#include <esp_camera.h>

namespace camera_service {
// 初始化采集，启动网络串流和单帧抓拍。
void begin();
// 驱动已初始化和近期确实收到画面是不同的状态。
bool ready();
bool hasRecentFrame();
bool streamReady();
bool captureReady();
String error();
String frameSize();
uint16_t sensorPid();
uint32_t sentFrames();
struct CaptureStats {
  uint32_t frames;
  uint32_t timeouts;
  uint32_t recoveries;
  int xclkHz;
  int jpegQuality;
};
CaptureStats captureStats();
struct PreviewTiming {
  // 复制 JPEG、解码各自耗费的微秒数，用于检查预览速度。
  uint32_t acquireUs = 0;
  uint32_t decodeUs = 0;
  bool fastDecoder = false;
};
// 把最新 JPEG 解码为屏幕预览。目标缓冲区有 height 行，每行占 stride
// 个 RGB565 像素，实际写入 width 列。摄像头和网络流的分辨率保持原样。
bool renderPreview(uint16_t* destination, uint16_t width, uint16_t height, uint16_t stride,
                   PreviewTiming& timing);

// 识别模块可直接借用驱动帧。成功后必须在处理完像素数据时调用 releaseFrame，
// 归还后不可再访问该帧。返回 nullptr 表示没有借到帧。
camera_fb_t* acquireFrame(uint32_t timeoutMs = 0);
void releaseFrame(camera_fb_t* fb);
// 把 JPEG 转成识别用的小幅 RGB565 图像，成功返回 true。
bool decodeSmall(const uint8_t* jpg, size_t len, uint16_t* out, uint16_t w, uint16_t h);

// 按键控制此开关。关闭后暂停取帧，屏幕和网络流都停止更新。
void setEnabled(bool en);
bool isEnabled();
} // namespace camera_service

