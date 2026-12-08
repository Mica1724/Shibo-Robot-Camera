#pragma once

#include <stdint.h>

namespace uart_service {
// UART1 与 S31 主板交换状态和探测帧，USB 串口提供本地只读诊断。
void begin(const char* firmwareVersion);
// 在主循环处理串口收发，参数用于填充摄像头心跳。
void tick(bool cameraReady, bool lightOn, uint32_t videoFrames);
// 同一次主板启动收到新鲜遥测和本端 ping 对应的 pong 后，才判定双向在线。
bool connected();
}  // namespace uart_service
