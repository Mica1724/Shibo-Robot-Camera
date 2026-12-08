#pragma once

// V7 摄像头触摸屏板使用 ESP32-S3-WROOM-1-N16R8。这里的数字表示芯片 GPIO，J4 后的编号表示连接器脚号。
namespace board {
// OV5640 的 DVP 并行数据线，按 D0 到 D7 的顺序交给摄像头驱动。
constexpr int cameraD0 = 11;  // OV5640 Y2, J4.19
constexpr int cameraD1 = 9;   // OV5640 Y3, J4.21
constexpr int cameraD2 = 8;   // OV5640 Y4, J4.22
constexpr int cameraD3 = 10;  // OV5640 Y5, J4.20
constexpr int cameraD4 = 12;  // OV5640 Y6, J4.18
constexpr int cameraD5 = 18;  // OV5640 Y7, J4.16
constexpr int cameraD6 = 17;  // OV5640 Y8, J4.14
constexpr int cameraD7 = 16;  // OV5640 Y9, J4.12
// 图像接口的外部时钟、像素时钟、帧同步和行有效信号。
constexpr int cameraXclk = 15;
constexpr int cameraPclk = 13;
constexpr int cameraVsync = 6;
constexpr int cameraHref = 7;
// SCCB 总线用于读取传感器 ID 和配置摄像头寄存器。
constexpr int cameraSda = 4;
constexpr int cameraScl = 5;
constexpr int cameraReset = -1; // 由硬件上拉，驱动层以 -1 表示无 GPIO 控制。
constexpr int cameraPwdn = -1;  // 由硬件下拉，驱动层以 -1 表示无 GPIO 控制。
constexpr int userKey = 20;     // SW2 低电平有效，SW1 连接 ESP_EN 用于复位。
constexpr int rgbData = 19;     // 输出经过 U8 到 D4、D5，灯珠数据格式为 24 位 GRB。
constexpr unsigned rgbCount = 2;
constexpr unsigned whiteLevel = 64; // 默认白光亮度，三个颜色分量都使用这个数值。
constexpr unsigned debounceMs = 35;

// 与轮足主板通信的 UART，收发引脚均按摄像头板一侧命名。
constexpr int wheelUartTx = 47;
constexpr int wheelUartRx = 48;
constexpr int wheelUartBaud = 115200;
} // namespace board

