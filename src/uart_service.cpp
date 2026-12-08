#include "uart_service.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <atomic>
#include <cmath>
#include <esp_system.h>
#include "board_link_protocol.h"
#include "board_pins.h"
#include "camera_service.h"
#include "light_driver.h"
#include "screen_service.h"
#include "touchscreen_driver.h"

namespace uart_service {
namespace {
// UART1 和 USB 调试串口各自维护行缓冲，收到完整换行后再解析。
HardwareSerial link(1);
BoardLink::LineReader linkReader, consoleReader;
// 屏幕等任务读取在线标志，遥测快照和收发计数由串口服务维护。
std::atomic<bool> online{false};
constexpr uint32_t kHeartbeatMs = 1000, kPingMs = 2000, kPongTimeoutMs = 5000;
uint32_t bootId = 0, sequence = 0, lastHeartbeat = 0, lastPing = 0, pingSequence = 0;
uint32_t rxBytes = 0, rxErrors = 0, telemetryFrames = 0, pongCount = 0, txDropped = 0;
uint32_t robotBoot = 0, lastTelemetry = 0, lastPong = 0;
bool robotSeen = false, telemetrySeen = false, pendingPing = false, pongSeen = false;
bool uartStarted = false;
const char* version = "";

struct Telemetry {
  bool ready = false, active = false, balanceRequested = false;
  float battery = 0, pitch = 0, roll = 0, yaw = 0, speed = 0;
  char fault[40]{};
} telemetry;

template <size_t Capacity>
bool send(StaticJsonDocument<Capacity>& doc) {
  // 先检查整帧及换行符能否进入发送缓冲区，空间不足时丢帧并计数。
  char line[320];
  const size_t length = measureJson(doc);
  if (doc.overflowed() || length >= sizeof(line) ||
      link.availableForWrite() < static_cast<int>(length + 1)) {
    ++txDropped;
    return false;
  }
  serializeJson(doc, line, sizeof(line));
  line[length] = '\n';
  if (link.write(reinterpret_cast<const uint8_t*>(line), length + 1) != length + 1) {
    ++txDropped;
    return false;
  }
  return true;
}

bool validNumber(JsonVariantConst field, float& value) {
  if (!field.is<float>()) return false;
  value = field.as<float>();
  return std::isfinite(value);
}

// 主板重启后重新建立遥测和 pong 的有效状态，避免混用两个启动周期的数据。
void selectRobotBoot(uint32_t id) {
  if (robotSeen && id == robotBoot) return;
  robotBoot = id;
  robotSeen = true;
  telemetrySeen = false;
  pongSeen = false;
}

bool receive(const char* line, uint32_t now) {
  StaticJsonDocument<1024> doc;
  if (!BoardLink::isSingleObjectLine(line) ||
      deserializeJson(doc, line, DeserializationOption::NestingLimit(6))) return false;
  BoardLink::Header header;
  const char* error = nullptr;
  if (!BoardLink::readHeader(doc.as<JsonObjectConst>(), "robot", header, error)) return false;

  // 只有 reply_to 对应最近一次发出的 ping 且 code 为 pong，才确认回程链路。
  if (strcmp(header.type, "ack") == 0) {
    if (!doc["reply_to"].is<uint32_t>() || !doc["ok"].is<bool>() ||
        !doc["code"].is<const char*>()) return false;
    if (pendingPing && doc["reply_to"].as<uint32_t>() == pingSequence &&
        doc["ok"].as<bool>() && BoardLink::exactString(doc["code"], "pong")) {
      selectRobotBoot(header.boot_id);
      pendingPing = false;
      pongSeen = true;
      lastPong = now;
      ++pongCount;
    }
    return true;
  }
  if (strcmp(header.type, "telemetry") != 0) return true;

  // 整帧字段校验通过后再更新遥测，错误帧不会覆盖上一份快照。
  Telemetry next;
  if (!doc["ready"].is<bool>() || !doc["active"].is<bool>() ||
      !doc["balance_requested"].is<bool>() || !doc["fault"].is<const char*>() ||
      !validNumber(doc["battery_v"], next.battery) || next.battery < 0 || next.battery > 100 ||
      !validNumber(doc["pitch_deg"], next.pitch) || !validNumber(doc["roll_deg"], next.roll) ||
      !validNumber(doc["yaw_deg"], next.yaw) || !validNumber(doc["speed_rad_s"], next.speed)) return false;
  const JsonString fault = doc["fault"].as<JsonString>();
  if (fault.size() >= sizeof(next.fault) || strlen(fault.c_str()) != fault.size()) return false;
  memcpy(next.fault, fault.c_str(), fault.size());
  next.ready = doc["ready"].as<bool>();
  next.active = doc["active"].as<bool>();
  next.balanceRequested = doc["balance_requested"].as<bool>();
  selectRobotBoot(header.boot_id);
  telemetry = next;
  telemetrySeen = true;
  lastTelemetry = now;
  ++telemetryFrames;
  return true;
}

bool telemetryFresh(uint32_t now) {
  return telemetrySeen && uint32_t(now - lastTelemetry) <= BoardLink::kLinkTimeoutMs;
}

bool pongFresh(uint32_t now) {
  return pongSeen && uint32_t(now - lastPong) <= kPongTimeoutMs;
}

// USB 状态行汇总摄像头、触控和主板诊断，主板实时数据只在遥测有效期内输出。
void printStatus(uint32_t now, bool lightOn) {
  StaticJsonDocument<1600> doc;
  doc["protocol"] = "wheelcam-jsonl-v1";
  doc["firmware"] = version;
  doc["sw2_pressed"] = digitalRead(board::userKey) == LOW;
  doc["light_requested"] = lightOn;
  const auto light = light_driver::stats();
  doc["light_ready"] = light.ready;
  doc["light_frames"] = light.sent;
  doc["light_errors"] = light.errors;
  doc["light_level"] = light.level;
  doc["uart_started"] = uartStarted;
  doc["connected"] = telemetryFresh(now) && pongFresh(now);
  doc["baud"] = board::wheelUartBaud;
  doc["rx_bytes"] = rxBytes;
  doc["parse_errors"] = rxErrors;
  doc["telemetry_frames"] = telemetryFrames;
  doc["pong_count"] = pongCount;
  doc["tx_dropped"] = txDropped;
  doc["camera_ready"] = camera_service::hasRecentFrame();
  doc["camera_initialized"] = camera_service::ready();
  doc["camera_enabled"] = camera_service::isEnabled();
  const auto preview = screen_service::previewStats();
  doc["lcd_preview_frames"] = preview.frames;
  doc["lcd_acquire_us"] = preview.acquireUs;
  doc["lcd_decode_us"] = preview.decodeUs;
  doc["lcd_write_us"] = preview.writeUs;
  doc["lcd_touch_us"] = preview.touchUs;
  doc["lcd_decoder"] = preview.fastDecoder ? "esp_new_jpeg" : "rom_4x";
  if (WiFi.isConnected()) doc["wifi_ip"] = WiFi.localIP().toString();
  doc["touch_ready"] = touchscreen_driver::touchReady();
  doc["touch_errors"] = touchscreen_driver::touchErrors();
  doc["video_frames"] = camera_service::sentFrames();
  const auto capture = camera_service::captureStats();
  doc["camera_frames"] = capture.frames;
  doc["camera_timeouts"] = capture.timeouts;
  doc["camera_recovery_attempts"] = capture.recoveries;
  doc["camera_xclk_hz"] = capture.xclkHz;
  doc["camera_jpeg_quality"] = capture.jpegQuality;
  doc["telemetry_valid"] = telemetryFresh(now);
  doc["telemetry_age_ms"] = telemetrySeen ? int64_t(uint32_t(now - lastTelemetry)) : -1;
  doc["pong_age_ms"] = pongSeen ? int64_t(uint32_t(now - lastPong)) : -1;
  if (telemetryFresh(now)) {
    auto robot = doc.createNestedObject("robot");
    robot["ready"] = telemetry.ready;
    robot["active"] = telemetry.active;
    robot["balance_requested"] = telemetry.balanceRequested;
    robot["battery_v"] = telemetry.battery;
    robot["pitch_deg"] = telemetry.pitch;
    robot["roll_deg"] = telemetry.roll;
    robot["yaw_deg"] = telemetry.yaw;
    robot["speed_rad_s"] = telemetry.speed;
    robot["fault"] = telemetry.fault;
  }
  if (doc.overflowed()) return;
  // 一次串口写入，避免灯光任务的日志插入状态帧。
  char output[1120] = "LINK_STATUS ";
  constexpr size_t prefix = sizeof("LINK_STATUS ") - 1;
  if (measureJson(doc) >= sizeof(output) - prefix) return;
  const size_t end = prefix + serializeJson(doc, output + prefix, sizeof(output) - prefix);
  output[end] = '\n';
  Serial.write(reinterpret_cast<const uint8_t*>(output), end + 1);
}

// USB 支持纯文本 link_status，也接受 cmd 字段为 link_status 的单行 JSON。
void serviceConsole(uint32_t now, bool lightOn) {
  consoleReader.expire(now);
  for (unsigned i = 0; i < 128 && Serial.available(); ++i) {
    if (consoleReader.push(char(Serial.read()), now) != BoardLink::Feed::Line) continue;
    const char* line = consoleReader.data();
    if (strcmp(line, "link_status") == 0) {
      printStatus(now, lightOn);
      continue;
    }
    StaticJsonDocument<128> request;
    if (BoardLink::isSingleObjectLine(line) &&
        !deserializeJson(request, line, DeserializationOption::NestingLimit(2)) &&
        BoardLink::exactString(request["cmd"], "link_status")) {
      printStatus(now, lightOn);
    }
  }
}
}  // namespace

void begin(const char* firmwareVersion) {
  version = firmwareVersion;
  link.setRxBufferSize(2048);
  link.setTxBufferSize(512);
  link.begin(board::wheelUartBaud, SERIAL_8N1, board::wheelUartRx, board::wheelUartTx);
  uartStarted = static_cast<bool>(link);
  // 每次启动生成本端标识，并让首轮循环立即发送心跳和 ping。
  bootId = esp_random();
  lastHeartbeat = millis() - kHeartbeatMs;
  lastPing = millis() - kPingMs;
}

void tick(bool cameraReady, bool lightOn, uint32_t videoFrames) {
  const uint32_t now = millis();
  if (!uartStarted) {
    serviceConsole(now, lightOn);
    return;
  }
  // 限制每轮串口处理量，避免持续串口输入长时间占用主循环。
  if (linkReader.expire(now)) ++rxErrors;
  for (unsigned i = 0; i < 512 && link.available(); ++i) {
    ++rxBytes;
    const auto result = linkReader.push(char(link.read()), now);
    if (result == BoardLink::Feed::Overflow ||
        (result == BoardLink::Feed::Line && !receive(linkReader.data(), now))) ++rxErrors;
  }

  // 心跳上报摄像头状态，ping 使用独立周期并记录序号等待主板确认。
  if (uint32_t(now - lastHeartbeat) >= kHeartbeatMs) {
    lastHeartbeat = now;
    StaticJsonDocument<384> doc;
    BoardLink::writeHeader(doc.to<JsonObject>(), "camera", "heartbeat", ++sequence, now, bootId);
    doc["camera_ready"] = cameraReady;
    doc["light_on"] = lightOn;
    // 协议要求 IP 始终是字符串，未联网时发送空字符串。
    if (WiFi.isConnected()) doc["ip"] = WiFi.localIP().toString();
    else doc["ip"] = "";
    doc["frames"] = videoFrames;
    send(doc);
  }
  if (uint32_t(now - lastPing) >= kPingMs) {
    lastPing = now;
    StaticJsonDocument<256> doc;
    BoardLink::writeHeader(doc.to<JsonObject>(), "camera", "ping", ++sequence, now, bootId);
    pendingPing = send(doc);
    pingSequence = sequence;
  }
  // 遥测和对应的 pong 都须在各自有效期内。在线状态变化时主动输出诊断。
  const bool current = telemetryFresh(now) && pongFresh(now);
  if (online.exchange(current, std::memory_order_relaxed) != current) printStatus(now, lightOn);
  serviceConsole(now, lightOn);
}

bool connected() { return online.load(std::memory_order_relaxed); }
}  // namespace uart_service
