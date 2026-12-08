#include "camera_service.h"
#include "fast_jpeg_preview.h"
#include "board_pins.h"
#include <atomic>
#include <esp_camera.h>
#include <driver/gpio.h>
#include <esp_http_server.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_jpg_decode.h>
#include "preview_scaler.h"
#include <algorithm>
#include <cstring>

namespace {
// 摄像头初始化成功、用户允许取帧、HTTP 服务启动是三种独立状态。
std::atomic<bool> cameraOk{false};
camera_config_t captureConfig{};
constexpr int kNormalXclkHz = 20000000;
constexpr int kPsramDmaXclkHz = 16000000;
constexpr int kNormalJpegQuality = 14;
constexpr int kRecoveryJpegQuality = 20;
std::atomic<int> activeXclkHz{kNormalXclkHz};
std::atomic<int> activeJpegQuality{kNormalJpegQuality};
bool streamOk = false;
bool captureOk = false;
std::atomic<bool> cameraEnabled{true};  // 上电默认开启，按键可暂停取帧。
String lastError;
String frameDimensions = "640x480";
std::atomic<uint16_t> pid{0};
// 分别记录发给网页的帧、缓存的新帧、取帧超时次数和重新初始化次数。
std::atomic<uint32_t> frames{0}, captures{0}, captureFailures{0}, captureRecoveries{0};
// 摄像头驱动和 ROM JPEG 解码器各有一把互斥锁，减少任务之间的阻塞。
SemaphoreHandle_t frameMutex = nullptr;
SemaphoreHandle_t romDecoderMutex = nullptr;
httpd_handle_t streamServer = nullptr;
httpd_handle_t captureServer = nullptr;
constexpr char boundary[] = "\r\n--wheelcam_frame\r\n";
constexpr char contentType[] = "multipart/x-mixed-replace;boundary=wheelcam_frame";

esp_err_t unavailable(httpd_req_t *req, const char *message) {
  httpd_resp_set_status(req, "503 Service Unavailable");
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, message, HTTPD_RESP_USE_STRLEN);
}

// 取得互斥锁后向驱动借帧。离开作用域时先归还帧，再解锁。
class FrameLease {
public:
  explicit FrameLease(TickType_t wait = pdMS_TO_TICKS(1500)) {
    if (!cameraOk || !cameraEnabled.load(std::memory_order_relaxed)) return;
    locked = frameMutex && xSemaphoreTake(frameMutex, wait) == pdTRUE;
    requested = locked && cameraOk.load(std::memory_order_relaxed) && cameraEnabled.load(std::memory_order_relaxed);
    if (requested) fb = esp_camera_fb_get();
  }
  ~FrameLease() {
    if (fb) esp_camera_fb_return(fb);
    if (locked) xSemaphoreGive(frameMutex);
  }
  FrameLease(const FrameLease&) = delete;
  FrameLease& operator=(const FrameLease&) = delete;
  // 只有实际向驱动请求取帧失败才算超时，抢锁失败不计入。
  bool timedOut() const { return requested && !fb; }
  camera_fb_t *fb = nullptr;
private:
  bool locked = false;
  bool requested = false;
};

// 预览、抓拍和串流各用自己的 JPEG 缓冲区。第一次使用时分配，
// 之后反复使用。解码或网络发送再慢，也不会一直占用驱动帧。
class JpegPayload {
public:
  bool prepare() {
    if (data) return true;
    // 有 PSRAM 时预留较大的缓冲区。帧太大时丢弃，避免持续扩大堆内存占用。
    const bool external = psramFound();
    capacity = external ? 256U * 1024U : 64U * 1024U;
    data = static_cast<uint8_t*>(heap_caps_malloc(capacity,
        MALLOC_CAP_8BIT | (external ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL)));
    return data != nullptr;
  }
  ~JpegPayload() { if (data) heap_caps_free(data); }
  JpegPayload() = default;
  JpegPayload(const JpegPayload&) = delete;
  JpegPayload& operator=(const JpegPayload&) = delete;
  uint8_t* data = nullptr;
  size_t capacity = 0;
  size_t length = 0;
};
JpegPayload streamPayload;
JpegPayload capturePayload;
JpegPayload previewPayload;

constexpr uint32_t kLatestFrameAgeMs = 1000;
constexpr uint32_t kRecoveryIntervalMs = 10000;
// 共享缓存只保留最新一帧，用序号判断消费者是否已经处理过。
SemaphoreHandle_t latestMutex = nullptr;
JpegPayload latestPayload;
uint32_t latestSequence = 0;
std::atomic<uint32_t> latestAt{0};
bool latestValid = false;

bool initSensor() {
  const esp_err_t result = esp_camera_init(&captureConfig);
  if (result != ESP_OK) {
    char message[96];
    snprintf(message, sizeof(message), "Camera init failed: %s (0x%x)", esp_err_to_name(result), result);
    Serial.println(message);
    return false;
  }
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor) {
    // PID 可确认识别到的传感器。设置画面左右镜像和自动白平衡。
    pid.store(sensor->id.PID, std::memory_order_relaxed);
    sensor->set_hmirror(sensor, 1);
    sensor->set_whitebal(sensor, 1);
    sensor->set_awb_gain(sensor, 1);
  }
  return true;
}

void captureTask(void*) {
  uint32_t lastRecovery = millis() - kRecoveryIntervalMs;
  for (;;) {
    if (!cameraEnabled.load(std::memory_order_relaxed)) {
      vTaskDelay(pdMS_TO_TICKS(30));
      continue;
    }

    bool captureFailed = false;
    {
      // 核对格式和长度后，把完整 JPEG 复制到共享缓存，让预览和网页都能读取。
      FrameLease frame(pdMS_TO_TICKS(20));
      if (frame.fb && frame.fb->format == PIXFORMAT_JPEG && frame.fb->buf &&
          frame.fb->len && frame.fb->len <= latestPayload.capacity) {
        xSemaphoreTake(latestMutex, portMAX_DELAY);
        if (cameraEnabled.load(std::memory_order_relaxed)) {
          memcpy(latestPayload.data, frame.fb->buf, frame.fb->len);
          latestPayload.length = frame.fb->len;
          latestAt.store(millis(), std::memory_order_relaxed);
          latestValid = true;
          ++latestSequence;
          captures.fetch_add(1, std::memory_order_relaxed);
        }
        xSemaphoreGive(latestMutex);
      } else {
        captureFailed = frame.timedOut();
      }
    }

    if (captureFailed) {
      captureFailures.fetch_add(1, std::memory_order_relaxed);
    }
    // 取帧超时后尝试恢复。两次重启至少相隔 10 秒，避免反复初始化。
    if ((captureFailed || !cameraOk.load(std::memory_order_relaxed)) &&
        millis() - lastRecovery >= kRecoveryIntervalMs &&
        xSemaphoreTake(frameMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      lastRecovery = millis();
      captureRecoveries.fetch_add(1, std::memory_order_relaxed);
      const bool initialized = cameraOk.exchange(false, std::memory_order_relaxed);
      if (initialized && esp_camera_deinit() == ESP_OK) {
        // 这块板的复位和掉电脚由硬件电阻固定。重启采集前先停掉旧的 XCLK。
        const auto xclk = static_cast<gpio_num_t>(board::cameraXclk);
        gpio_reset_pin(xclk);
        gpio_set_direction(xclk, GPIO_MODE_OUTPUT);
        gpio_set_level(xclk, 0);
        vTaskDelay(pdMS_TO_TICKS(75));
      }
      if (captureConfig.fb_location == CAMERA_FB_IN_PSRAM) {
        // 随工程附带的 S3 驱动在 16 MHz XCLK 下启用直接写入 PSRAM 的 DMA，
        // 省掉从片内 DMA 缓冲区再复制一次的步骤。
        if (captureConfig.xclk_freq_hz == kNormalXclkHz) {
          captureConfig.xclk_freq_hz = kPsramDmaXclkHz;
        } else if (captureConfig.jpeg_quality == kNormalJpegQuality) {
          // 仍有超时时提高压缩程度，减小单帧 JPEG 占用的 DMA 缓冲区空间。
          captureConfig.jpeg_quality = kRecoveryJpegQuality;
        }
      }
      const bool recovered = initSensor();
      activeXclkHz.store(captureConfig.xclk_freq_hz, std::memory_order_relaxed);
      activeJpegQuality.store(captureConfig.jpeg_quality, std::memory_order_relaxed);
      cameraOk.store(recovered, std::memory_order_relaxed);
      Serial.printf("[camera] capture restart initialized=%u\n", recovered);
      xSemaphoreGive(frameMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// 消费者只在检查和复制共享 JPEG 时加锁。传入序号可跳过重复帧，
// 超过一秒的旧帧不能作为实时画面。解码和发送都在解锁后进行。
bool copyLatest(JpegPayload& payload, uint32_t* lastSequence, uint32_t waitMs) {
  if (!payload.prepare()) return false;
  const uint32_t started = millis();
  while (cameraEnabled.load(std::memory_order_relaxed)) {
    if (latestMutex && xSemaphoreTake(latestMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      const bool available = latestValid && millis() - latestAt.load(std::memory_order_relaxed) <= kLatestFrameAgeMs &&
          (!lastSequence || *lastSequence != latestSequence) && latestPayload.length <= payload.capacity;
      if (available) {
        memcpy(payload.data, latestPayload.data, latestPayload.length);
        payload.length = latestPayload.length;
        if (lastSequence) *lastSequence = latestSequence;
      }
      xSemaphoreGive(latestMutex);
      if (available) return true;
    }
    if (millis() - started >= waitMs) break;
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return false;
}

struct PreviewDecoder {
  const uint8_t* jpeg;
  size_t length;
  uint16_t* output;
  uint16_t dw, dh, stride, sw = 0, sh = 0;
  bool valid = false;
  PreviewDecoder(const uint8_t* input, size_t size, uint16_t* destination,
                 uint16_t width, uint16_t height, uint16_t rowStride)
      : jpeg(input), length(size), output(destination), dw(width), dh(height), stride(rowStride) {}
};
size_t previewRead(void* argument, size_t index, uint8_t* buffer, size_t length) {
  auto& decoder = *static_cast<PreviewDecoder*>(argument);
  if (index > decoder.length) return 0;
  const size_t count = std::min(length, decoder.length - index);
  if (buffer && count) memcpy(buffer, decoder.jpeg + index, count);
  return count;
}
bool previewWrite(void* argument, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t* data) {
  auto& decoder = *static_cast<PreviewDecoder*>(argument);
  // 空数据回调先给出图像尺寸，校验后才允许写入后续的 RGB 像素块。
  if (!data) {
    if (x == 0 && y == 0) {
      decoder.sw = w; decoder.sh = h;
      decoder.valid = w > 0 && h > 0 && w <= 640 && h <= 480;
    }
    return decoder.valid;
  }
  if (!decoder.valid) return false;
  return preview_scaler::tile(decoder.output, decoder.stride, decoder.dw, decoder.dh,
                             decoder.sw, decoder.sh, x, y, w, h, data);
}

esp_err_t captureHandler(httpd_req_t *req) {
  if (!cameraOk) return unavailable(req, "Camera initialization failed. Check status on port 80.");
  if (!cameraEnabled.load(std::memory_order_relaxed)) return unavailable(req, "Camera is disabled. Long-press the button to enable.");
  if (!copyLatest(capturePayload, nullptr, 1000)) return unavailable(req, "No recent camera frame.");
  if (!cameraEnabled.load(std::memory_order_relaxed)) return unavailable(req, "Camera is disabled.");
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=wheelcam.jpg");
  return httpd_resp_send(req, reinterpret_cast<const char *>(capturePayload.data), capturePayload.length);
}

esp_err_t streamHandler(httpd_req_t *req) {
  if (!cameraOk) return unavailable(req, "Camera initialization failed. Check status on port 80.");
  if (!cameraEnabled.load(std::memory_order_relaxed)) return unavailable(req, "Camera is disabled. Long-press the button to enable.");
  if (!streamPayload.prepare()) return unavailable(req, "JPEG transmit buffer allocation failed.");
  httpd_resp_set_type(req, contentType);
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  // 此服务同一时间处理一个 MJPEG 请求。持续串流时，80 端口的管理页
  // 和 82 端口的抓拍分别在其他任务运行。
  uint32_t sequence = 0;
  while (cameraEnabled.load(std::memory_order_relaxed)) {
    if (!copyLatest(streamPayload, &sequence, 1500)) {
      if (!sequence) return unavailable(req, "No recent camera frame.");
      break;
    }
    if (!cameraEnabled.load(std::memory_order_relaxed)) break;
    char header[96];
    const int count = snprintf(header, sizeof(header),
        "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
        static_cast<unsigned>(streamPayload.length));
    if (count < 0 || static_cast<size_t>(count) >= sizeof(header)) return ESP_FAIL;
    // 浏览器靠边界标记和每帧的长度拆出 JPEG。发送时只使用串流自己的副本。
    esp_err_t result = httpd_resp_send_chunk(req, boundary, sizeof(boundary) - 1);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, header, count);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req,
        reinterpret_cast<const char *>(streamPayload.data), streamPayload.length);
    if (result != ESP_OK) return result;
    frames.fetch_add(1, std::memory_order_relaxed);
  }
  return httpd_resp_send_chunk(req, nullptr, 0);
}

bool startServer(httpd_handle_t *handle, uint16_t port, uint16_t ctrlPort,
                 const char *uri, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = port;
  config.ctrl_port = ctrlPort;
  config.stack_size = 6144;
  config.max_open_sockets = 2;
  config.max_uri_handlers = 2;
  config.lru_purge_enable = true;
  config.recv_wait_timeout = 3;
  config.send_wait_timeout = 3;
  esp_err_t result = httpd_start(handle, &config);
  if (result != ESP_OK) {
    Serial.printf("HTTP %u start failed: 0x%x\n", port, result);
    return false;
  }
  httpd_uri_t endpoint{};
  endpoint.uri = uri;
  endpoint.method = HTTP_GET;
  endpoint.handler = handler;
  result = httpd_register_uri_handler(*handle, &endpoint);
  if (result != ESP_OK) {
    httpd_stop(*handle);
    *handle = nullptr;
    return false;
  }
  return true;
}
} // namespace

namespace camera_service {
void begin() {
  frameMutex = xSemaphoreCreateMutex();
  romDecoderMutex = xSemaphoreCreateMutex();
  latestMutex = xSemaphoreCreateMutex();
  if (!frameMutex || !romDecoderMutex || !latestMutex) {
    lastError = "Camera mutex allocation failed";
    return;
  }
  camera_config_t& config = captureConfig;
  // LEDC 输出 OV5640 的 XCLK。D0～D7 为并行数据线，PCLK、VSYNC、HREF
  // 描述像素和画面的时序，SCCB 用来读写传感器寄存器。
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = board::cameraD0;
  config.pin_d1 = board::cameraD1;
  config.pin_d2 = board::cameraD2;
  config.pin_d3 = board::cameraD3;
  config.pin_d4 = board::cameraD4;
  config.pin_d5 = board::cameraD5;
  config.pin_d6 = board::cameraD6;
  config.pin_d7 = board::cameraD7;
  config.pin_xclk = board::cameraXclk;
  config.pin_pclk = board::cameraPclk;
  config.pin_vsync = board::cameraVsync;
  config.pin_href = board::cameraHref;
  config.pin_sccb_sda = board::cameraSda;
  config.pin_sccb_scl = board::cameraScl;
  config.pin_pwdn = board::cameraPwdn;
  config.pin_reset = board::cameraReset;
  config.xclk_freq_hz = kNormalXclkHz;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = kNormalJpegQuality;
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  // VGA JPEG 默认用两块 PSRAM 帧缓冲区，队列优先保留新帧。
  // 采集任务复制后立即归还驱动缓冲区，避免串流拖慢本地预览。
  config.grab_mode = CAMERA_GRAB_LATEST;
  if (!psramFound()) {
    // 未检测到 PSRAM 时降到 QVGA，改用一块片内帧缓冲区。
    config.frame_size = FRAMESIZE_QVGA;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    frameDimensions = "320x240";
  }
  if (!latestPayload.prepare()) {
    lastError = "Camera frame cache allocation failed";
  } else if (!initSensor()) {
    lastError = "Camera initialization failed";
  } else {
    cameraOk.store(true, std::memory_order_relaxed);
    if (xTaskCreatePinnedToCore(captureTask, "camera_capture", 4096, nullptr, 2, nullptr, 1) != pdPASS) {
      cameraOk.store(false, std::memory_order_relaxed);
      esp_camera_deinit();
      lastError = "Camera capture task could not start";
    } else {
      Serial.printf("Camera ready, PID=0x%04x, JPEG %s\n", sensorPid(), frameDimensions.c_str());
    }
  }
  // 即使没接摄像头也启动 HTTP 端点，便于查看初始化错误。
  streamOk = startServer(&streamServer, 81, 32768, "/stream", streamHandler);
  captureOk = startServer(&captureServer, 82, 32769, "/capture", captureHandler);
}
bool ready() { return cameraOk.load(std::memory_order_relaxed); }
bool hasRecentFrame() {
  const uint32_t capturedAt = latestAt.load(std::memory_order_relaxed);
  return isEnabled() && capturedAt && millis() - capturedAt <= kLatestFrameAgeMs;
}
bool streamReady() { return streamOk; }
bool captureReady() { return captureOk; }
String error() { return lastError; }
String frameSize() { return frameDimensions; }
uint16_t sensorPid() { return pid.load(std::memory_order_relaxed); }
uint32_t sentFrames() { return frames.load(std::memory_order_relaxed); }
CaptureStats captureStats() {
  return {captures.load(std::memory_order_relaxed), captureFailures.load(std::memory_order_relaxed),
          captureRecoveries.load(std::memory_order_relaxed),
          activeXclkHz.load(std::memory_order_relaxed), activeJpegQuality.load(std::memory_order_relaxed)};
}

camera_fb_t* acquireFrame(uint32_t timeoutMs) {
  if (!cameraOk || !cameraEnabled.load(std::memory_order_relaxed) || !frameMutex) return nullptr;
  TickType_t wait = timeoutMs ? pdMS_TO_TICKS(timeoutMs) : 0;
  if (xSemaphoreTake(frameMutex, wait) != pdTRUE) return nullptr;
  camera_fb_t* fb = cameraOk.load(std::memory_order_relaxed) && cameraEnabled.load(std::memory_order_relaxed)
      ? esp_camera_fb_get() : nullptr;
  if (!fb) xSemaphoreGive(frameMutex);
  return fb;
}

void releaseFrame(camera_fb_t* fb) {
  if (!fb) return; // 获取失败时，acquireFrame 已处理解锁。
  esp_camera_fb_return(fb);
  if (frameMutex) xSemaphoreGive(frameMutex);
}

bool decodeSmall(const uint8_t* jpg, size_t len, uint16_t* out, uint16_t w, uint16_t h) {
  if (!jpg || !len || !out || !w || !h) return false;
  struct SmallDecoder {
    const uint8_t* jpeg; size_t length;
    uint16_t* output; uint16_t dw, dh, stride;
    uint16_t sw = 0, sh = 0; bool valid = false;
    SmallDecoder(const uint8_t* j, size_t l, uint16_t* o, uint16_t w2, uint16_t h2)
      : jpeg(j), length(l), output(o), dw(w2), dh(h2), stride(w2) {}
  };
  SmallDecoder d(jpg, len, out, w, h);
  auto read = [](void* arg, size_t index, uint8_t* buf, size_t length) -> size_t {
    auto& dec = *static_cast<SmallDecoder*>(arg);
    if (index >= dec.length) return 0;
    size_t n = std::min(length, dec.length - index);
    memcpy(buf, dec.jpeg + index, n);
    return n;
  };
  auto write = [](void* arg, uint16_t x, uint16_t y, uint16_t w2, uint16_t h2, uint8_t* data) -> bool {
    (void)x; (void)y; (void)w2; (void)h2;
    auto& dec = *static_cast<SmallDecoder*>(arg);
    if (!data) { if (x == 0 && y == 0) { dec.sw = w2; dec.sh = h2; dec.valid = w2 > 0 && h2 > 0 && w2 <= 640 && h2 <= 480; } return dec.valid; }
    if (!dec.valid) return false;
    return preview_scaler::tile(dec.output, dec.stride, dec.dw, dec.dh, dec.sw, dec.sh, x, y, w2, h2, data);
  };
  if (!romDecoderMutex || xSemaphoreTake(romDecoderMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
  // 识别用小图在解码时先按 1/8 缩小，再逐块写入指定大小的 RGB565 缓冲区。
  const bool decoded = esp_jpg_decode(len, JPG_SCALE_8X, read, write, &d) == ESP_OK && d.valid;
  xSemaphoreGive(romDecoderMutex);
  return decoded;
}
bool renderPreview(uint16_t* destination, uint16_t width, uint16_t height, uint16_t stride,
                   PreviewTiming& timing) {
  timing = {};
  if (!cameraOk || !cameraEnabled.load(std::memory_order_relaxed) || !destination || !width || !height ||
      width > 240 || height > 284 || stride < width) return false;

  const uint32_t acquireStarted = micros();
  // 屏幕只读取尚未处理的新帧，没有新帧时不等待下一次采集。
  static uint32_t sequence = 0;
  const bool copied = copyLatest(previewPayload, &sequence, 0);
  timing.acquireUs = micros() - acquireStarted;
  if (!copied) return false;

  // 优先让快速解码器直接生成屏幕大小的 RGB565。它不支持当前缓冲区
  // 或无法解码该帧时，改用 ROM 解码和逐块缩放。
  const uint32_t decodeStarted = micros();
  timing.fastDecoder = stride == width && fast_jpeg_preview::decode(
      previewPayload.data, previewPayload.length, destination, width, height);
  bool decoded = timing.fastDecoder;
  if (!decoded && xSemaphoreTake(romDecoderMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    PreviewDecoder decoder{previewPayload.data, previewPayload.length, destination, width, height, stride};
    decoded = esp_jpg_decode(decoder.length, JPG_SCALE_4X, previewRead, previewWrite, &decoder) == ESP_OK
        && decoder.valid;
    xSemaphoreGive(romDecoderMutex);
  }
  timing.decodeUs = micros() - decodeStarted;
  return decoded;
}
void setEnabled(bool en) {
  cameraEnabled.store(en, std::memory_order_relaxed);
  // 暂停时清掉旧帧的有效标记。再次开启后等新帧进入缓存才恢复画面。
  if (!en && latestMutex && xSemaphoreTake(latestMutex, portMAX_DELAY) == pdTRUE) {
    latestValid = false;
    latestAt.store(0, std::memory_order_relaxed);
    xSemaphoreGive(latestMutex);
  }
}
bool isEnabled() { return cameraEnabled.load(std::memory_order_relaxed); }
} // namespace camera_service

