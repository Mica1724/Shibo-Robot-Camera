#include "light_driver.h"
#include "board_pins.h"
#include <driver/rmt.h>
#include <freertos/FreeRTOS.h>
#include <atomic>

namespace {
constexpr rmt_channel_t channel = RMT_CHANNEL_0;
std::atomic<bool> initialized{false};
std::atomic<uint32_t> sent{0}, errors{0};
std::atomic<int> lastLevel{-1};
// 脉冲缓冲区由灯光任务独占，发送完成前保持缓冲区内容。
rmt_item32_t items[board::rgbCount * 24 + 1]{};
constexpr uint32_t kTransmitTimeoutMs = 25;
} // namespace

namespace light_driver {
bool begin() {
  rmt_config_t config = RMT_DEFAULT_CONFIG_TX(static_cast<gpio_num_t>(board::rgbData), channel);
  config.clk_div = 8; // APB 时钟为 80 MHz，分频后每个 RMT 计时单位是 100 ns。
  // 单个 RMT 内存块只能存 48 项，两颗灯珠的数据加复位项需要两个块。
  config.mem_block_num = 2;
  config.tx_config.loop_en = false;
  config.tx_config.carrier_en = false;
  config.tx_config.idle_output_en = true;
  config.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
  if (rmt_config(&config) != ESP_OK) return false;
  if (rmt_driver_install(channel, 0, 0) != ESP_OK) return false;
  initialized.store(true, std::memory_order_relaxed);
  return true;
}

bool white(uint8_t level) {
  if (!initialized.load(std::memory_order_relaxed)) return false;
  // 开始异步输出前先检查上一帧已结束，避免覆盖传输中的数据。
  if (rmt_wait_tx_done(channel, 0) != ESP_OK) {
    rmt_tx_stop(channel);
    initialized.store(false, std::memory_order_relaxed);
    errors.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  unsigned index = 0;
  for (unsigned led = 0; led < board::rgbCount; ++led) {
    // 每颗灯按 G、R、B 顺序发送，先发最高位，三个颜色分量相等时显示白色。
    for (unsigned component = 0; component < 3; ++component) {
      for (int bit = 7; bit >= 0; --bit) {
        const bool one = (level & (1U << bit)) != 0;
        items[index].level0 = 1;
        items[index].duration0 = one ? 9 : 3;
        items[index].level1 = 0;
        items[index].duration1 = one ? 12 : 18;
        ++index;
      }
    }
  }
  // 波形以器件资料的详细时序表为依据。比特 0 的高、低电平分别为 0.3、1.8 微秒。
  // 比特 1 的高、低电平分别为 0.9、1.2 微秒，随后保持低电平 300 微秒复位。
  items[index].level0 = 0;
  items[index].duration0 = 3000;
  items[index].level1 = 0;
  items[index].duration1 = 1;
  if (rmt_write_items(channel, items, index + 1, false) != ESP_OK) {
    errors.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  // 发送超时后停止 RMT 并标记驱动不可用，让上层停止继续写灯。
  if (rmt_wait_tx_done(channel, pdMS_TO_TICKS(kTransmitTimeoutMs)) != ESP_OK) {
    rmt_tx_stop(channel);
    initialized.store(false, std::memory_order_relaxed);
    errors.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  lastLevel.store(level, std::memory_order_relaxed);
  sent.fetch_add(1, std::memory_order_relaxed);
  return true;
}

Stats stats() {
  return {initialized.load(std::memory_order_relaxed), sent.load(std::memory_order_relaxed),
          errors.load(std::memory_order_relaxed), lastLevel.load(std::memory_order_relaxed)};
}
} // namespace light_driver

