#include "wifi_service.h"
#include <WiFi.h>
#include <Arduino.h>

namespace {
// 缓存用于界面显示的 IPv4 地址和目标网络名称，均预留字符串结束符。
char ipStr[16] = {0};
char ssidStr[33] = {0};
}

namespace wifi_service {
void begin(const char* ssid, const char* password) {
  strncpy(ssidStr, ssid, sizeof(ssidStr) - 1);
  ssidStr[sizeof(ssidStr) - 1] = '\0';
  // 使用 STA 模式加入已有网络，由 WiFi 库异步建立连接。
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
}

bool connected() { return WiFi.status() == WL_CONNECTED; }

const char* ip() {
  if (connected()) {
    IPAddress addr = WiFi.localIP();
    snprintf(ipStr, sizeof(ipStr), "%d.%d.%d.%d", addr[0], addr[1], addr[2], addr[3]);
  } else {
    // 断开后清空地址，以免界面继续显示上一条连接的 IP。
    ipStr[0] = '\0';
  }
  return ipStr;
}

const char* ssid() { return ssidStr; }
}  // namespace wifi_service
