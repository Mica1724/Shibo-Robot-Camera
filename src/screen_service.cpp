#include "screen_service.h"
#include <atomic>
#include "touchscreen_driver.h"
#include "touchscreen_ui.h"
#include "camera_service.h"
#include "wifi_service.h"
#include "uart_service.h"
#include <esp_heap_caps.h>
#include <ctime>

namespace screen_service {
namespace {
Callbacks callbacks{};
// 预览通常按约 66 毫秒间隔更新，连接状态和时间栏单独刷新。
constexpr uint32_t kPreviewFrameMs = 66;
constexpr uint32_t kUiRefreshMs = 1000;
std::atomic<uint32_t> presentedPreviewFrames{0};
std::atomic<uint32_t> acquireUs{0}, decodeUs{0}, writeUs{0}, touchUs{0};
std::atomic<bool> fastDecoder{false};

static_assert(touchscreen_ui::kPreviewX == 0 && touchscreen_ui::kPreviewWidth == touchscreen_ui::kWidth,
              "The preview rows must be contiguous in the full-screen framebuffer");

void task(void*) {
  // 为 240 × 284 像素的 RGB565 全屏画布分配对齐的内部内存。
  constexpr size_t bytes = 240 * 284 * sizeof(uint16_t);
  auto* canvas = static_cast<uint16_t*>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (!canvas) { Serial.println("[screen] canvas fail"); vTaskDelete(nullptr); return; }

  bool armed = false, dirty = true, prevLight = false, prevCam = true;
  bool prevCameraReady = false, prevRobotConnected = false, prevWifi = false;
  uint32_t lastFrame = 0, lastUi = 0, lastAct = 0;

  for (;;) {
    touchscreen_driver::TouchPoint pt{};
    const uint32_t touchStarted = micros();
    const bool touchRead = touchscreen_driver::readTouch(pt);
    touchUs.store(micros() - touchStarted, std::memory_order_relaxed);
    // 一次触摸只触发一次动作。等手指松开再接收下一次点击，并限制连续触发的间隔。
    if (touchRead) {
      if (!pt.pressed) armed = true;
      else if (armed) { armed = false;
        if (millis() - lastAct >= 100) { lastAct = millis();
          if (touchscreen_ui::hitTest(pt.x, pt.y) == touchscreen_ui::Action::ToggleLight && callbacks.toggleLight)
            callbacks.toggleLight();
          dirty = true;
        }
      }
    }
    bool light = callbacks.lightOn ? callbacks.lightOn() : false;
    bool camEn = camera_service::isEnabled();
    const bool cameraReady = camera_service::hasRecentFrame();
    const bool robotConnected = uart_service::connected();
    const bool wifiConnected = wifi_service::connected();
    const bool previewActive = camEn && cameraReady;

    uint32_t now = millis();
    const bool refreshUi = dirty || light != prevLight || camEn != prevCam ||
        cameraReady != prevCameraReady || robotConnected != prevRobotConnected ||
        wifiConnected != prevWifi || now - lastUi >= kUiRefreshMs;
    // 状态变化时重画控件。状态未变时也定期更新时钟显示。
    if (refreshUi) {
      touchscreen_ui::State st{};
      st.cameraReady = cameraReady; st.lightOn = light;
      st.cameraEnabled = camEn; st.touchReady = touchscreen_driver::touchReady();
      st.wifiConnected = wifiConnected;
      st.robotConnected = robotConnected;
      strncpy(st.ssid, wifi_service::ssid(), 32); st.ssid[32] = 0;
      strncpy(st.ip, wifi_service::ip(), 15); st.ip[15] = 0;
      time_t t; time(&t); struct tm *tm = localtime(&t);
      if (tm && tm->tm_year >= 124) snprintf(st.timeStr, 16, "%02d:%02d:%02d", tm->tm_hour, tm->tm_min, tm->tm_sec);
      else snprintf(st.timeStr, 16, "--:--:--");
      touchscreen_ui::render(st, canvas);

      if (previewActive) {
        // 有实时画面时只刷新预览区以外的顶部和底部，保留屏幕上的上一帧。
        constexpr uint16_t footerY = touchscreen_ui::kPreviewY + touchscreen_ui::kPreviewHeight;
        touchscreen_driver::writeRect(0, 0, touchscreen_ui::kWidth, touchscreen_ui::kPreviewY, canvas);
        touchscreen_driver::writeRect(0, footerY, touchscreen_ui::kWidth,
            touchscreen_ui::kHeight - footerY, canvas + footerY * touchscreen_ui::kWidth);
      } else {
        touchscreen_driver::writeRect(0, 0, touchscreen_ui::kWidth, touchscreen_ui::kHeight, canvas);
      }
      touchscreen_driver::setBacklight(true);
      lastUi = now;
      prevLight = light;
      prevCam = camEn;
      prevCameraReady = cameraReady;
      prevRobotConnected = robotConnected;
      prevWifi = wifiConnected;
      dirty = false;
    }

    // 将最新画面解码到画布的预览区，再通过屏幕驱动局部刷屏。
    if (previewActive && (refreshUi || now - lastFrame >= kPreviewFrameMs)) {
      auto *preview = canvas + touchscreen_ui::kPreviewY * touchscreen_ui::kWidth;
      lastFrame = now;
      camera_service::PreviewTiming timing;
      const bool decoded = camera_service::renderPreview(preview, touchscreen_ui::kPreviewWidth,
          touchscreen_ui::kPreviewHeight, touchscreen_ui::kWidth, timing);
      acquireUs.store(timing.acquireUs, std::memory_order_relaxed);
      decodeUs.store(timing.decodeUs, std::memory_order_relaxed);
      if (decoded) {
        fastDecoder.store(timing.fastDecoder, std::memory_order_relaxed);
        const uint32_t writeStarted = micros();
        touchscreen_driver::writeRect(0, touchscreen_ui::kPreviewY,
            touchscreen_ui::kPreviewWidth, touchscreen_ui::kPreviewHeight, preview);
        writeUs.store(micros() - writeStarted, std::memory_order_relaxed);
        presentedPreviewFrames.fetch_add(1, std::memory_order_relaxed);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
}  // namespace

void begin(const Callbacks& cb) {
  callbacks = cb;
  xTaskCreatePinnedToCore(task, "screen", 8192, nullptr, 1, nullptr, 1);
}

// 返回预览帧数和分阶段耗时，供串口状态查询时定位刷屏瓶颈。
PreviewStats previewStats() {
  return {presentedPreviewFrames.load(std::memory_order_relaxed), acquireUs.load(std::memory_order_relaxed),
          decodeUs.load(std::memory_order_relaxed), writeUs.load(std::memory_order_relaxed),
          touchUs.load(std::memory_order_relaxed),
          fastDecoder.load(std::memory_order_relaxed)};
}
}  // namespace screen_service
