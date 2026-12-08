#include "touchscreen_driver.h"

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <sdkconfig.h>
#include <atomic>

// 面板使用 ST7789_2 的初始化序列，由 TFT_eSPI 负责。
// 刷图时通过独立的 FSPI 先发 RGB565 高字节，避免 ESP32-S3 上 pushColors 的双重字节交换。

namespace touchscreen_driver {
namespace {
// LCD 使用 SPI 单向写入。MOSI、SCK 分别是 GPIO38、GPIO39，GPIO40 区分命令和数据。
constexpr int kLcdMosi = 38;
constexpr int kLcdSck = 39;
constexpr int kLcdDc = 40;
constexpr int kBacklight = 2;
// CST816D 走 100 kHz I2C，GPIO14 复位，GPIO42 接触摸中断。
constexpr int kTouchSda = 1;
constexpr int kTouchScl = 21;
constexpr int kTouchReset = 14;
constexpr int kTouchIrq = 42;
constexpr uint8_t kTouchAddress = 0x15;
constexpr uint32_t kSpiHz = 40000000;  // ST7789 的 SPI 写入频率设为 40 MHz
constexpr uint32_t kI2cHz = 100000;
constexpr size_t kChunkPixels = 512;

// 摄像头的 SCCB 若占用一个硬件 I2C 控制器，触摸就选另一个。
#if defined(CONFIG_SCCB_HARDWARE_I2C_PORT1) && CONFIG_SCCB_HARDWARE_I2C_PORT1
constexpr uint8_t kTouchI2cPort = 0;
#elif defined(CONFIG_SCCB_HARDWARE_I2C_PORT0) && CONFIG_SCCB_HARDWARE_I2C_PORT0
constexpr uint8_t kTouchI2cPort = 1;
#else
constexpr uint8_t kTouchI2cPort = 1;
#endif

enum class DisplayFault : uint8_t { None, NotInitialized, InitFailed };
enum class TouchFault : uint8_t {
  None, NotInitialized, I2cStartFailed, NotResponding, IdentityReadFailed,
  IdentityInvalid, SampleReadFailed, InvalidFingerCount,
  CoordinateOutOfRange
};

TFT_eSPI tft = TFT_eSPI();
SPIClass dataSpi(FSPI);
TwoWire touchWire(kTouchI2cPort);
bool touchWireStarted = false;
// 屏幕任务负责读写设备，其他任务可通过原子变量读取状态和计数。
std::atomic<bool> lcdReady{false};
std::atomic<bool> cstReady{false};
std::atomic<uint8_t> cstChipId{0};
std::atomic<uint8_t> cstFirmware{0};
std::atomic<uint32_t> cstErrors{0};
std::atomic<DisplayFault> lcdFault{DisplayFault::NotInitialized};
std::atomic<TouchFault> cstFault{TouchFault::NotInitialized};

// 先写寄存器地址，再用重复起始信号读取。发送失败或少读字节都返回 false。
bool i2cRead(uint8_t reg, uint8_t *out, size_t length) {
  touchWire.beginTransmission(kTouchAddress);
  touchWire.write(reg);
  if (touchWire.endTransmission(false) != 0) return false;
  return touchWire.requestFrom(static_cast<uint8_t>(kTouchAddress),
                               static_cast<uint8_t>(length)) == length &&
         touchWire.readBytes(out, length) == length;
}

#include <functional>

// 将内存中的 RGB565 像素转换成高字节在前的 SPI 字节流。
void sendPixelBytes(const uint16_t *pixels, size_t count) {
  // 每批在栈上打包 128 个像素（256 字节），一次写入 SPI。
  constexpr size_t kChunkPix = 128;
  uint8_t chunk[kChunkPix * 2];
  const uint8_t *src = reinterpret_cast<const uint8_t*>(pixels);
  size_t left = count;
  while (left) {
    const size_t n = left < kChunkPix ? left : kChunkPix;
    const uint8_t *s = src;
    uint8_t *d = chunk;
    for (size_t i = 0; i < n; ++i) {
      d[0] = s[1];  // 小端内存中的 s[1] 是高字节，先发送
      d[1] = s[0];
      s += 2;
      d += 2;
    }
    dataSpi.writeBytes(chunk, n * 2);
    src = s;
    left -= n;
  }
}

}  // namespace

bool beginDisplay() {
  pinMode(kBacklight, OUTPUT);
  digitalWrite(kBacklight, HIGH);

  // 发送面板初始化命令并清成黑屏。这个写入接口无法读回面板状态。
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  Serial.printf("[lcd] TFT_eSPI init done, w=%d h=%d\n", tft.width(), tft.height());

  // 配置用于写像素的 FSPI，此处只指定 SCK 和 MOSI。
  pinMode(kLcdDc, OUTPUT);
  digitalWrite(kLcdDc, HIGH);
  dataSpi.begin(kLcdSck, -1, kLcdMosi, -1);

  lcdReady.store(true);
  lcdFault.store(DisplayFault::None);
  return true;
}

// GPIO42 的下降沿表示触摸控制器有事件。中断只置标记，I2C 读取交给屏幕任务。

static volatile bool touchIrqFlag = false;

static void IRAM_ATTR onTouchIrq() { touchIrqFlag = true; }

bool beginTouch() {
  if (!touchWireStarted) {
    // 同一次运行只配置一次总线，随后用设备寄存器验证是否能通信。
    touchWire.begin(kTouchSda, kTouchScl, kI2cHz);
    touchWireStarted = true;
  }

  // 复位低电平保持 5 ms，拉回高电平后等 50 ms 让芯片启动。
  pinMode(kTouchReset, OUTPUT);
  digitalWrite(kTouchReset, HIGH);
  delay(50);
  digitalWrite(kTouchReset, LOW);
  delay(5);
  digitalWrite(kTouchReset, HIGH);
  delay(50);

  pinMode(kTouchIrq, INPUT);
  ::attachInterrupt(kTouchIrq, onTouchIrq, FALLING);

  // 0xA7 是芯片 ID，当前接受 0xB6。0xA9 记录固件版本，两次读取都成功才置就绪。
  uint8_t id = 0;
  if (!i2cRead(0xA7, &id, 1)) {
    cstFault.store(TouchFault::NotResponding);
    return false;
  }
  cstChipId.store(id);
  if (id != 0xB6) {
    cstFault.store(TouchFault::IdentityInvalid);
    return false;
  }
  uint8_t fw = 0;
  if (!i2cRead(0xA9, &fw, 1)) {
    cstFault.store(TouchFault::IdentityReadFailed);
    return false;
  }
  cstFirmware.store(fw);
  cstReady.store(true);
  cstFault.store(TouchFault::None);
  return true;
}

bool displayReady() { return lcdReady.load(std::memory_order_relaxed); }
bool touchReady() { return cstReady.load(std::memory_order_relaxed); }

// 背光使能为低电平有效，输出 LOW 点亮，输出 HIGH 关闭。
void setBacklight(bool on) { digitalWrite(kBacklight, on ? LOW : HIGH); }

bool readTouch(TouchPoint &out) {
  out = TouchPoint{};
  if (!cstReady.load(std::memory_order_relaxed)) return false;
  // 当前定时轮询 0x01～0x06，下面的 IRQ 门控未启用。
  // if (!touchIrqFlag) return false;
  // touchIrqFlag = false;
  uint8_t data_raw[6] = {};
  if (!i2cRead(0x01, data_raw, 6)) {
    // 采样读失败只累加通信错误，屏幕任务会忽略这一笔结果。
    cstErrors.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  out.gesture = data_raw[0];
  out.fingers = data_raw[1];

  // 无触点或收到抬起事件都表示正常释放。按钮使用单指触点。
  if (out.fingers == 0) { out.pressed = false; return true; }
  if (out.fingers > 1) { cstFault.store(TouchFault::InvalidFingerCount); return false; }

  // 每个坐标占 12 位，由高寄存器的低 4 位和随后的低字节拼成。
  // X 高寄存器还存放事件类型，取最高 2 位。
  out.event  = data_raw[2] >> 6;
  if (out.event == 1) return true;
  out.xHigh  = data_raw[3];
  out.xLow   = 0;
  out.yHigh  = data_raw[5];
  out.yLow   = 0;

  out.x = (uint16_t(data_raw[2] & 0x0F) << 8) | data_raw[3];
  out.y = (uint16_t(data_raw[4] & 0x0F) << 8) | data_raw[5];

  // 触摸和竖屏界面共用 X/Y 坐标。超出 240×284 的采样无效。
  if (out.x >= width || out.y >= height) {
    cstFault.store(TouchFault::CoordinateOutOfRange);
    return false;
  }
  out.pressed = true;
  return true;
}

void writeRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
               const uint16_t *pixels) {
  if (!lcdReady.load(std::memory_order_relaxed) || !pixels || !w || !h) return;

  // 一次 SPI 事务设置列、行窗口，再连续写入这块区域的像素。
  dataSpi.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));

  // CASET 设置列范围，末列坐标也包含在写入窗口内。
  uint8_t buf[4];
  digitalWrite(kLcdDc, LOW);
  dataSpi.write(0x2A);
  digitalWrite(kLcdDc, HIGH);
  buf[0] = x >> 8; buf[1] = x & 0xFF;
  buf[2] = (x + w - 1) >> 8; buf[3] = (x + w - 1) & 0xFF;
  dataSpi.writeBytes(buf, 4);

  // RASET 设置行范围。D/C 拉低发送命令，拉高发送参数。
  digitalWrite(kLcdDc, LOW);
  dataSpi.write(0x2B);
  digitalWrite(kLcdDc, HIGH);
  buf[0] = y >> 8; buf[1] = y & 0xFF;
  buf[2] = (y + h - 1) >> 8; buf[3] = (y + h - 1) & 0xFF;
  dataSpi.writeBytes(buf, 4);

  // RAMWR 让面板开始接收窗口内的像素。
  digitalWrite(kLcdDc, LOW);
  dataSpi.write(0x2C);
  digitalWrite(kLcdDc, HIGH);

  // 每批最多转换 512 个像素，复用同一段栈上缓冲区。
  uint8_t chunk[kChunkPixels * 2];
  size_t left = size_t(w) * h;
  const uint16_t *src = pixels;
  while (left) {
    const size_t count = left < kChunkPixels ? left : kChunkPixels;
    for (size_t i = 0; i < count; ++i) {
      const uint16_t pixel = *src++;
      chunk[i * 2] = uint8_t(pixel >> 8);
      chunk[i * 2 + 1] = uint8_t(pixel);
    }
    dataSpi.writeBytes(chunk, count * 2);
    left -= count;
  }
  dataSpi.endTransaction();
}

void fill(uint16_t color) {
  if (!lcdReady.load(std::memory_order_relaxed)) return;
  // 整屏使用同一颜色时由 TFT_eSPI 执行填充。
  tft.fillScreen(color);
}

uint8_t touchChipId() { return cstChipId.load(std::memory_order_relaxed); }
uint8_t touchFirmware() { return cstFirmware.load(std::memory_order_relaxed); }
uint32_t touchErrors() { return cstErrors.load(std::memory_order_relaxed); }

const char *displayError() {
  switch (lcdFault.load(std::memory_order_relaxed)) {
    case DisplayFault::None: return "";
    case DisplayFault::InitFailed: return "lcd_init_failed";
    default: return "lcd_not_initialized";
  }
}
// 返回最近记录的触摸故障。单次采样读失败见 touchErrors() 计数。
const char *touchError() {
  switch (cstFault.load(std::memory_order_relaxed)) {
    case TouchFault::None: return "";
    case TouchFault::I2cStartFailed: return "touch_i2c_start_failed";
    case TouchFault::NotResponding: return "touch_not_responding";
    case TouchFault::IdentityReadFailed: return "touch_identity_read_failed";
    case TouchFault::IdentityInvalid: return "touch_identity_invalid";
    case TouchFault::SampleReadFailed: return "touch_sample_read_failed";
    case TouchFault::InvalidFingerCount: return "touch_invalid_finger_count";
    case TouchFault::CoordinateOutOfRange: return "touch_coordinate_out_of_range";
    default: return "touch_not_initialized";
  }
}
}  // namespace touchscreen_driver
