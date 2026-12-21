# 控制器与驱动工具

[返回项目首页](../README.md) · [六轴实验记录](../experiments/README.md)

## ESP32-S3 工程

三个控制器分别建立本地 Wi-Fi 热点，手机或电脑连接对应热点后，通过串口启动日志里显示的网关打开控制页。控制器之间没有同步链路。每个工程单独配置 `include/wifi_config.h`，示例文件随源码提供。

| PlatformIO 工程 | 控制对象 | 热点名称 |
| --- | --- | --- |
| [esp32_s3_n16r8](esp32_s3_n16r8/) | 双路板 A、B 各两台 M2006 | `DengFOC-4xM2006` |
| [esp32_s3_m3508_single](esp32_s3_m3508_single/) | 单路板 M3508，axis0 | `DengFOC-M3508-Single` |
| [esp32_s3_n16r8_slave](esp32_s3_n16r8_slave/) | 双路板 M3508，axis1 | `DengFOC-M3508-Dual` |

The [`wabc_gateway/`](wabc_gateway/) example adds a W ESP32-S3 gateway and
ESP-NOW nodes for A/B/C motor control, a unified web UI, low-load telemetry,
and persistent cumulative-position records. It requires locally generated
`link_key.h`, `link_config.h`, and `gateway_config.h` headers; the checked-in
`*.example.h` files are templates only.

`slave` 来自旧工程名。当前版本直接通过 UART 控制双路板的 axis1，已移除旧 SPI 转发功能。

## USB 调试工具

- [m2006_axis1](m2006_axis1/) 包含 M2006 的单轴与双轴配置、编码器诊断、速度和电流测试、绕线及离线单元测试。
- [m3508_axis0](m3508_axis0/) 包含双路板 axis0 的 SPI 校准脚本，以及单路板的 KV 换算与写入脚本。运行前逐个核对脚本适用的板型。
- [m3508_axis1](m3508_axis1/) 包含双路板 M3508 axis1 的 SPI 校准脚本。

部分脚本会修改配置、保存到 Flash 或让电机运动。先阅读文件头、接线和参数。多板同时接入时应核对设备身份。历史脚本中的 KV 和电流值依赖测试条件。

## 驱动器源码与外部资源

[DengFOC 固件目录](dengfoc-odrive源代码/dengfoc-odrive/) 保留 ODrive 源码、构建配置及随附许可。[ASCII 协议](dengfoc-odrive源代码/dengfoc-odrive/docs/ascii-protocol.md) 中的 `sc` 为扩展指令，实际支持情况取决于板载固件版本。ESP32 构建与驱动器固件构建相互独立。

- [ODrive v0.5.1 手册](https://github.com/odriverobotics/ODrive/tree/fw-v0.5.1/docs)
- [ODriveUI 独立项目](https://github.com/OpenMachineware/ODriveUI)
- [ODrive 许可](dengfoc-odrive源代码/dengfoc-odrive/LICENSE.md) 和 [固件许可](dengfoc-odrive源代码/dengfoc-odrive/Firmware/LICENSE)。各第三方组件保留原有版权与许可声明。

## M2006 离线回归测试

在仓库根目录用 Python 3.9 运行。测试使用模拟设备，不需要驱动板。

```sh
python -m pip install odrive==0.5.2.post0 pyusb==1.2.1
python -m unittest discover -s deng/m2006_axis1 -p "test_axis1_*.py"
```

如果 64 位 Windows 的 Python 3.9 将架构报告为空字符串，旧版 libfibre 会拒绝加载。确认使用 x64 Python 后，可仅对测试进程指定架构。

```powershell
python -c "import platform, unittest; platform.machine=lambda:'AMD64'; unittest.main(module=None, argv=['unittest','discover','-s','deng/m2006_axis1','-p','test_axis1_*.py'])"
```
