# Shibo-Robot-Camera

世博轮足机器人的摄像头与触摸屏扩展板固件。ESP32-S3 读取 OV5640 摄像头并在 240 × 284 屏幕上预览，通过 UART1 与轮足 S31 主板交换 JSON Lines 状态。

## PCB 工程

`hardware/Shibo-Robot-Camera.epro2` 是嘉立创 EDA 专业版工程，可在嘉立创 EDA 中导入。

## 编译与烧录

用 VS Code 和 PlatformIO 打开仓库根目录。默认环境 `screen_test` 对应 ESP32-S3、16 MB Flash 与 OPI PSRAM。Windows 上请将工程放在纯 ASCII 路径下，例如 `D:\projects\Shibo-Robot-Camera`，以便当前工具链生成链接映射文件。

配网时，将 `include/wifi_credentials.example.h` 复制为 `include/wifi_credentials.h`，在副本中填写 Wi-Fi 名称和密码。这个副本已加入 Git 忽略规则。没有该文件时可直接编译，板子使用本地屏幕和串口功能。

```powershell
pio run -e screen_test
pio run -e screen_test -t upload --upload-port COM4
pio device monitor -b 115200 -p COM4
```

将命令里的 `COM4` 换成摄像头板实际的端口。短按 SW2 切换 RGB 补光，按住 0.8–5 秒后松开可切换摄像头采集。接入同一 Wi-Fi 后，可通过 `http://<板子IP>:81/stream` 查看 MJPEG 视频，或通过 `http://<板子IP>:82/capture` 获取单帧图像。

## 代码位置

- `include/board_pins.h` 与 `src/camera_service.cpp` 配置摄像头和 UART 引脚以及采集参数。
- `src/touchscreen_driver.cpp` 驱动 SPI 屏幕和 I²C 触摸芯片，`src/touchscreen_ui.cpp` 绘制界面。
- `src/main.cpp` 启动按键、补光、摄像头等功能，`src/uart_service.cpp` 实现 JSON Lines 收发。

TFT_eSPI、Espressif JPEG 解码库和字体分别附有上游许可文件。
