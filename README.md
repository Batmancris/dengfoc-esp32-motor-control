# DengFOC 电机控制与六轴调参实验

使用三块 ESP32-S3，通过 UART 控制四台 M2006 和两台 M3508。每个控制器提供独立的 Wi-Fi 网页，支持速度与位置控制、状态读取和故障查看。仓库还包含 USB 调试脚本、DengFOC 驱动器源码和可复现的调参实验。

[控制器与工具](deng/README.md) · [实验数据与图表](experiments/README.md) · [六轴参数表](experiments/data/six_motor_selected_parameters.csv)

> **上电前请核对板型、轴号与限流。** 单路 M3508 工程在驱动器空闲时会尝试将运行时电流上限设为 **10 A**，进入闭环前也会检查该值。历史调参实验使用 **3 A**。请先核对 [MOTOR_CURRENT_LIMIT_A](deng/esp32_s3_m3508_single/src/main.cpp) 与实际设备和负载。网页停止依赖网络和串口通信，请配备独立急停措施。

## 选择工程和接线

| ESP32-S3 工程 | 驱动板 | 电机 | ESP32 RX | ESP32 TX |
| --- | --- | --- | --- | --- |
| [四轴 M2006](deng/esp32_s3_n16r8/) | 双路 A | 1、2 号，axis0 / 1 | GPIO16 | GPIO15 |
| 同一四轴控制器 | 双路 B | 3、4 号，axis0 / 1 | GPIO17 | GPIO18 |
| [单路 M3508](deng/esp32_s3_m3508_single/) | 单路 | axis0 | GPIO18 | GPIO17 |
| [双路板 M3508](deng/esp32_s3_n16r8_slave/) | 双路 | axis1 | GPIO17 | GPIO18 |

For a multi-board wireless example that combines these controllers behind one
ESP32-S3 gateway, see [`deng/wabc_gateway/`](deng/wabc_gateway/): W provides a
SoftAP/web UI and ESP-NOW bridge for A (single M3508), B (two single-channel
M2006 boards), and C (one M3508 on a dual-axis board).

驱动板 TX 接 ESP32 RX，驱动板 RX 接 ESP32 TX，双方共地。两种 M3508 工程的引脚方向相反。三块 ESP32 独立工作，当前版本没有跨板同步功能。

## 编译与使用

安装 PlatformIO 后，在选定的工程目录中执行以下步骤。以四轴工程为例，使用 PowerShell 复制模板。已有本地配置时保留原文件。

```powershell
Set-Location deng/esp32_s3_n16r8
if (-not (Test-Path include/wifi_config.h)) {
    Copy-Item include/wifi_config.example.h include/wifi_config.h
}
```

1. 编辑 `include/wifi_config.h`，设置独立的 8–63 字节热点密码。Git 忽略此文件。空密码无法通过编译。
2. 运行 `pio run`。核实接线、限流、驱动板类型和目标串口后，用 PlatformIO 的 Upload 功能烧录所选 ESP32。
3. 使用 `pio device monitor` 查看启动日志，连接对应热点，打开日志显示的网关地址。先检查在线状态、校准状态和各项错误。
4. 驱动器 UART 默认按 `115200 8N1` 配置。更改通信速率时同步修改驱动器设置和工程的 `UART_BAUD`。PlatformIO 的 `monitor_speed` 用于 USB 调试。

网页通过本地热点提供控制功能，只在可信的测试环境中使用。位置和速度按电机转子圈数与圈每秒表示，减速器输出需要按实际减速比换算。

## 六轴实验

[实验目录](experiments/) 保留四块驱动板的采样数据、速度环 PI 与位置环 P 扫描、峰值电流和重复验证。下图展示各目标速度下的速度跟踪误差。不同电机的负载、采样和重复次数可能不同。

![六轴速度跟踪误差验证](experiments/figures/png/final_velocity_validation.png)

## 仓库范围

原始设备档案、硬件序列号、重复手册、教学视频、安装包、机械模型和构建缓存保留在本地。公开实验使用板卡代号。固件与第三方资源的来源及许可见[目录说明](deng/README.md#驱动器源码与外部资源)。
