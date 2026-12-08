#include <Arduino.h>
#include <atomic>
#include <sys/time.h>
#include "board_pins.h"
#include "camera_service.h"
#include "light_driver.h"
#include "touchscreen_driver.h"
#include "screen_service.h"
#include "wifi_service.h"
#include "uart_service.h"
#if __has_include("wifi_credentials.h")
#include "wifi_credentials.h"
#endif

namespace {
// 按键和触摸任务都能改灯光目标，灯光任务负责把目标写到实体灯珠。
std::atomic<bool> desiredLight{false};
constexpr char kFirmwareVersion[] = "camera-uart-v1.9";
// SW2 松开时按按住的时长分流。短按切换补光，长按切换摄像头。
constexpr uint32_t kLongPressMs = 800;
constexpr uint32_t kMaxPressMs = 5000;
constexpr uint32_t kMaxKeySampleGapMs = 60;
constexpr uint32_t kLightRetryMs = 50;
constexpr uint32_t kLightRefreshMs = 500;

bool lightOn() { return desiredLight.load(); }
void toggleLight() {
  bool previous = desiredLight.load();
  while (!desiredLight.compare_exchange_weak(previous, !previous)) {}
  Serial.printf("[light] requested %s\n", previous ? "OFF" : "ON");
}

void toggleCamera() {
  const bool enabled = !camera_service::isEnabled();
  camera_service::setEnabled(enabled);
  Serial.printf("[btn] cam %s\n", enabled ? "ON" : "OFF");
}

void keyTask(void*) {
  // SW2 使用上拉输入，GPIO 读到低电平代表按下。
  pinMode(board::userKey, INPUT_PULLUP);
  bool raw = digitalRead(board::userKey) == LOW;
  bool stable = raw;
  bool armed = false;
  bool validPress = false;
  uint32_t changedAt = millis();
  uint32_t lastSample = changedAt;
  uint32_t pressedAt = 0;

  for (;;) {
    const uint32_t now = millis();
    const bool sample = digitalRead(board::userKey) == LOW;
    if (now - lastSample > kMaxKeySampleGapMs) {
      // 采样间隔过长时丢弃这次手势，等检测到稳定松开后再接收下一次按键。
      raw = stable = sample;
      changedAt = now;
      armed = false;
      validPress = false;
    } else if (sample != raw) {
      raw = sample;
      changedAt = now;
    }
    lastSample = now;

    // 电平保持不变达到消抖时间后，才更新稳定的按键状态。
    if (now - changedAt >= board::debounceMs) {
      if (stable != raw) {
        stable = raw;
        if (stable) {
          validPress = armed;
          armed = false;
          pressedAt = changedAt;
          if (validPress) Serial.println("[btn] sw2 down");
        } else {
          if (validPress) {
            const uint32_t held = changedAt - pressedAt;
            Serial.printf("[btn] sw2 up held_ms=%lu\n", static_cast<unsigned long>(held));
            if (held < kLongPressMs) {
              Serial.println("[btn] light short press");
              toggleLight();
            } else if (held <= kMaxPressMs) {
              toggleCamera();
            }
          }
          validPress = false;
        }
      }
      // 先确认稳定松开，避免上电时已经按住被当成一次有效动作。
      if (!stable) armed = true;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// 灯光任务独占 RMT 输出，目标变化时尽快发送，稳定后降低刷新频率。
void lightTask(void*) {
  if (!light_driver::begin()) {
    Serial.println("[light] RMT initialization failed");
    vTaskDelete(nullptr);
    return;
  }

  bool applied = false;
  bool frameSent = false;
  uint32_t lastSent = millis() - kLightRetryMs;
  for (;;) {
    const uint32_t now = millis();
    const bool requested = lightOn();
    const bool pending = !frameSent || requested != applied;
    const uint32_t interval = pending ? kLightRetryMs : kLightRefreshMs;
    if (now - lastSent >= interval) {
      lastSent = now;
      frameSent = light_driver::white(requested ? board::whiteLevel : 0);
      if (frameSent) {
        applied = requested;
      } else if (!light_driver::stats().ready) {
        Serial.println("[light] RMT output stopped after transmit timeout");
        vTaskDelete(nullptr);
        return;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
}  // namespace

// 上电流程依次启动串口、按键和补光任务，再初始化联网、显示、触摸及摄像头。
void setup() {
  Serial.begin(115200); delay(200);
  Serial.printf("Camera-S3 | %s\n", kFirmwareVersion);
  uart_service::begin(kFirmwareVersion);
  if (xTaskCreatePinnedToCore(keyTask, "sw2", 2048, nullptr, 1, nullptr, 1) != pdPASS)
    Serial.println("[btn] task creation failed");
  if (xTaskCreatePinnedToCore(lightTask, "light", 3072, nullptr, 1, nullptr, 1) != pdPASS)
    Serial.println("[light] task creation failed");
#if __has_include("wifi_credentials.h")
  wifi_service::begin(wifi_credentials::ssid, wifi_credentials::password);
  Serial.println("[wifi] connecting...");
  // 等 Wi-Fi 最多 15 秒。等待期间继续处理与轮足主板的串口通信。
  uint32_t t = millis();
  while (!wifi_service::connected() && millis() - t < 15000) {
    uart_service::tick(false, lightOn(), 0);
    delay(10);
  }
  Serial.printf("[wifi] ok=%u ip=%s\n", wifi_service::connected(), wifi_service::ip());
  // Wi-Fi 就绪后同步网络时间，供屏幕状态栏使用。
  if (wifi_service::connected()) configTime(8*3600, 0, "ntp.aliyun.com", "pool.ntp.org");
#endif

  touchscreen_driver::beginDisplay();
  bool tOk = touchscreen_driver::beginTouch();
  Serial.printf("[init] display touch=%u id=0x%02x\n", tOk, touchscreen_driver::touchChipId());

  // 摄像头负责采集，屏幕任务从摄像头服务取最新帧进行预览。
  camera_service::begin();
  screen_service::Callbacks cb{lightOn, toggleLight, toggleCamera};
  screen_service::begin(cb);
}

void loop() {
  // 主循环收发轮足板的串口消息，并提供摄像头新鲜帧、灯光和累计发送帧数供状态查询。
  uart_service::tick(camera_service::hasRecentFrame(),
                     lightOn(), camera_service::sentFrames());
  delay(10);
}
