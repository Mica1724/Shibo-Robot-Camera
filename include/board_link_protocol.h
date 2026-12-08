#pragma once

// S3 摄像头与 S31 主板共用的 JSONL 协议，定义行分帧和字段校验。
#include <ArduinoJson.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace BoardLink {
// 每行的长度上限不包含换行符及缓冲区中的 NUL 结束符。
constexpr size_t kMaxLine = 768;
constexpr size_t kMaxObjects = 3;
constexpr uint32_t kLinkTimeoutMs = 3000;
constexpr uint32_t kVisionTimeoutMs = 500;
constexpr uint32_t kPartialTimeoutMs = 250;

enum class Feed { None, Line, Overflow };

// 按字节收帧并去掉 CRLF 结尾的 CR。坏帧一直丢弃到下一个 LF。
class LineReader {
public:
  Feed push(char c, uint32_t now) {
    if (ready_) { length_ = 0; pending_cr_ = ready_ = false; }
    expire(now);
    if (c == '\n') {
      pending_cr_ = false;
      if (discard_) { discard_ = false; length_ = 0; return Feed::None; }
      if (!length_) return Feed::None;
      text_[length_] = '\0';
      ready_ = true;
      return Feed::Line;
    }
    if (discard_) return Feed::None;
    last_ms_ = now;
    // 内嵌 NUL 会让 JSON 解析提前结束，应舍弃整行。
    if (c == '\0') return discard();
    if (pending_cr_) {
      pending_cr_ = false;
      if (!append('\r')) return discard();
    }
    if (c == '\r') { pending_cr_ = true; return Feed::None; }
    if (!append(c)) return discard();
    return Feed::None;
  }

  // 半帧等待超时后舍弃余下字节，直到收到新的换行边界。
  bool expire(uint32_t now) {
    if (!ready_ && !discard_ && (length_ || pending_cr_) &&
        static_cast<uint32_t>(now - last_ms_) >= kPartialTimeoutMs) {
      discard_ = true;
      length_ = 0;
      pending_cr_ = false;
      return true;
    }
    return false;
  }
  const char* data() const { return text_; }
  void reset() {
    length_ = 0; last_ms_ = 0;
    discard_ = pending_cr_ = ready_ = false;
    text_[0] = '\0';
  }
private:
  bool append(char c) {
    if (length_ >= kMaxLine) return false;
    text_[length_++] = c;
    text_[length_] = '\0';
    return true;
  }
  Feed discard() {
    discard_ = true; length_ = 0; pending_cr_ = false; text_[0] = '\0';
    return Feed::Overflow;
  }
  char text_[kMaxLine + 1]{};
  size_t length_ = 0;
  uint32_t last_ms_ = 0;
  bool discard_ = false, pending_cr_ = false, ready_ = false;
};

// ArduinoJson 读到完整值就会停止。先检查每行只含一个对象，拒绝拼接对象和尾部杂字节。
inline bool isSingleObjectLine(const char* text) {
  if (!text) return false;
  char stack[32]; size_t depth = 0;
  bool started = false, ended = false, quoted = false, escaped = false;
  for (size_t i = 0; text[i]; ++i) {
    const unsigned char c = static_cast<unsigned char>(text[i]);
    if (i >= kMaxLine) return false;
    if (quoted) {
      if (c < 0x20) return false;
      if (escaped) escaped = false;
      else if (c == '\\') escaped = true;
      else if (c == '"') quoted = false;
      continue;
    }
    const bool space = c == ' ' || c == '\t' || c == '\r' || c == '\n';
    if (!started) {
      if (space) continue;
      if (c != '{') return false;
      started = true;
    } else if (ended) {
      if (!space) return false;
      continue;
    }
    if (c == '"') quoted = true;
    else if (c == '{' || c == '[') {
      if (depth == sizeof(stack)) return false;
      stack[depth++] = static_cast<char>(c);
    } else if (c == '}' || c == ']') {
      if (!depth || stack[depth - 1] != (c == '}' ? '{' : '[')) return false;
      if (--depth == 0) ended = true;
    } else if (c < 0x20 && !space) return false;
  }
  return started && ended && !quoted && !escaped && depth == 0;
}

// seq 是发送序号，ms 是发送端启动后毫秒数，boot_id 区分重启前后的帧。
struct Header {
  uint32_t seq = 0, ms = 0, boot_id = 0;
  char type[16]{};
};
struct Object {
  uint16_t class_id = 0, cx = 0, cy = 0, w = 0, h = 0;
  float confidence = 0;
  bool distance_known = false;
  uint32_t distance_mm = 0;
  char label[32]{};
};
// test 区分测试数据。目标框坐标与尺寸均以像素为单位。
struct Vision {
  uint32_t frame_id = 0;
  uint16_t width = 0, height = 0;
  bool test = false;
  uint8_t count = 0;
  Object objects[kMaxObjects]{};
};

inline bool fail(const char*& error, const char* reason) {
  error = reason;
  return false;
}
inline bool validType(const char* type) {
  return type && (!strcmp(type,"heartbeat") || !strcmp(type,"telemetry") ||
      !strcmp(type,"vision") || !strcmp(type,"ack") || !strcmp(type,"ping"));
}
inline bool exactString(JsonVariantConst value, const char* expected) {
  if (!expected || !value.is<const char*>()) return false;
  const JsonString text = value.as<JsonString>();
  return text.size() == strlen(expected) && !memcmp(text.c_str(), expected, text.size());
}

// 校验版本、来源和消息类型等通用字段，全部通过后才覆盖输出。
inline bool readHeader(JsonObjectConst doc, const char* expectedSrc,
                       Header& output, const char*& error) {
  error = nullptr;
  if (doc.isNull()) return fail(error,"object_required");
  if (!doc["v"].is<uint32_t>() || doc["v"].as<uint32_t>() != 1)
    return fail(error,"unsupported_version");
  if ((!expectedSrc || (strcmp(expectedSrc,"camera") && strcmp(expectedSrc,"robot"))) ||
      !exactString(doc["src"],expectedSrc)) return fail(error,"invalid_source");
  if (!doc["type"].is<const char*>()) return fail(error,"invalid_type");
  const JsonString type = doc["type"].as<JsonString>();
  if (type.size() >= sizeof(output.type) || strlen(type.c_str()) != type.size() ||
      !validType(type.c_str())) return fail(error,"invalid_type");
  if (!doc["seq"].is<uint32_t>() || !doc["ms"].is<uint32_t>() ||
      !doc["boot_id"].is<uint32_t>()) return fail(error,"invalid_header_integer");
  Header next;
  next.seq = doc["seq"].as<uint32_t>();
  next.ms = doc["ms"].as<uint32_t>();
  next.boot_id = doc["boot_id"].as<uint32_t>();
  memcpy(next.type,type.c_str(),type.size());
  next.type[type.size()] = '\0';
  output = next;
  return true;
}

inline void writeHeader(JsonObject doc, const char* src, const char* type,
                        uint32_t seq, uint32_t now, uint32_t boot_id) {
  doc["v"] = 1;
  doc["type"] = type;
  doc["seq"] = seq;
  doc["src"] = src;
  doc["ms"] = now;
  doc["boot_id"] = boot_id;
}

// 校验图像尺寸、目标数量、像素框和距离。distance_mm 为 null 时表示距离未知。
inline bool readVision(JsonObjectConst doc, Vision& output, const char*& error) {
  error = nullptr;
  if (doc.isNull()) return fail(error,"object_required");
  if (!doc["frame_id"].is<uint32_t>()) return fail(error,"invalid_frame_id");
  if (!doc["width"].is<uint16_t>() || !doc["height"].is<uint16_t>())
    return fail(error,"invalid_dimensions");
  const uint16_t width = doc["width"].as<uint16_t>();
  const uint16_t height = doc["height"].as<uint16_t>();
  if (!width || width > 4096 || !height || height > 4096)
    return fail(error,"invalid_dimensions");
  if (doc.containsKey("test") && !doc["test"].is<bool>()) return fail(error,"invalid_test_flag");
  if (!doc["objects"].is<JsonArrayConst>()) return fail(error,"objects_required");
  const JsonArrayConst objects = doc["objects"].as<JsonArrayConst>();
  if (objects.size() > kMaxObjects) return fail(error,"too_many_objects");
  Vision next;
  next.frame_id = doc["frame_id"].as<uint32_t>();
  next.width = width; next.height = height;
  next.test = doc["test"] | false;
  next.count = static_cast<uint8_t>(objects.size());
  uint8_t index = 0;
  for (JsonVariantConst value : objects) {
    if (!value.is<JsonObjectConst>()) return fail(error,"object_entry_required");
    const JsonObjectConst item = value.as<JsonObjectConst>();
    Object& object = next.objects[index++];
    if (!item["class_id"].is<uint16_t>()) return fail(error,"invalid_class_id");
    object.class_id = item["class_id"].as<uint16_t>();
    if (!item["label"].is<const char*>()) return fail(error,"invalid_label");
    const JsonString label = item["label"].as<JsonString>();
    if (label.size() > sizeof(object.label) - 1) return fail(error,"label_too_long");
    for (size_t i = 0; i < label.size(); ++i) {
      const unsigned char c = static_cast<unsigned char>(label.c_str()[i]);
      if (c < 0x20 || c == 0x7F) return fail(error,"invalid_label");
    }
    memcpy(object.label,label.c_str(),label.size());
    object.label[label.size()] = '\0';
    if (!item["confidence"].is<float>()) return fail(error,"invalid_confidence");
    // 转为 float 前先校验范围，避免舍入把越界值变成合法边界值。
    const double confidence = item["confidence"].as<double>();
    if (!isfinite(confidence) || confidence < 0 || confidence > 1)
      return fail(error,"invalid_confidence");
    object.confidence = static_cast<float>(confidence);
    const char* coordinates[] = {"cx","cy","w","h"};
    for (const char* key : coordinates)
      if (!item[key].is<uint16_t>()) return fail(error,"invalid_bbox");
    object.cx = item["cx"].as<uint16_t>(); object.cy = item["cy"].as<uint16_t>();
    object.w = item["w"].as<uint16_t>(); object.h = item["h"].as<uint16_t>();
    if (object.cx >= width || object.cy >= height || !object.w || !object.h ||
        object.w > width || object.h > height) return fail(error,"invalid_bbox");
    if (!item.containsKey("distance_mm")) return fail(error,"distance_required");
    if (!item["distance_mm"].isNull()) {
      if (!item["distance_mm"].is<uint32_t>()) return fail(error,"invalid_distance");
      const uint32_t distance = item["distance_mm"].as<uint32_t>();
      if (!distance || distance > 100000) return fail(error,"invalid_distance");
      object.distance_known = true; object.distance_mm = distance;
    }
  }
  output = next;
  return true;
}

inline void writeVision(JsonObject doc, const Vision& vision) {
  doc["frame_id"] = vision.frame_id;
  doc["width"] = vision.width; doc["height"] = vision.height;
  doc["test"] = vision.test;
  JsonArray objects = doc.createNestedArray("objects");
  for (uint8_t i = 0; i < vision.count && i < kMaxObjects; ++i) {
    const Object& object = vision.objects[i];
    JsonObject item = objects.createNestedObject();
    item["class_id"] = object.class_id;
    // 把标签复制到 JSON 文档中，以便原识别结果释放后仍可序列化。
    item["label"] = JsonString(object.label, JsonString::Copied);
    item["confidence"] = object.confidence;
    item["cx"] = object.cx; item["cy"] = object.cy;
    item["w"] = object.w; item["h"] = object.h;
    if (object.distance_known) item["distance_mm"] = object.distance_mm;
    else item["distance_mm"] = nullptr;
  }
}
} // namespace BoardLink
