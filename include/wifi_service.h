#pragma once

namespace wifi_service {
// 以客户端模式发起连接，通过 connected() 查询当前状态。
void begin(const char* ssid, const char* password);
bool connected();
// 返回当前 IPv4 地址。断开时返回空字符串，地址文本使用内部缓冲。
const char* ip();
// 返回启动连接时缓存的目标网络名称。
const char* ssid();
}  // namespace wifi_service
