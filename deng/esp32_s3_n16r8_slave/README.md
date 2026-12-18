# Dual-board M3508 controller

This replaces the former SPI bridge firmware. The ESP32-S3 now controls one M3508 directly on axis 1 of the DengFOC dual-axis board. It is a standalone project and does not need the four-M2006 ESP32 to be connected.

## Wiring

| ESP32-S3 | DengFOC dual-axis board | Use |
| --- | --- | --- |
| GPIO17 (RX), GPIO18 (TX) | UART | Axis 1 / M3508 |
| GND | GND | Common ground |

## Build and connect

Copy `include/wifi_config.example.h` to `include/wifi_config.h` and set your own 8–63 byte AP password. Keep the local header out of Git. Run `pio run` from this directory.

## Web control

Connect to Wi-Fi `DengFOC-M3508-Dual` using the password from your local config. Open the gateway address shown in the USB serial monitor.

The page reports state, errors, encoder feedback, and Iq. It supports velocity and position control, stop to IDLE, error clearing, and saving configuration. Existing PID values are not changed. Boot sends no motion or ODrive configuration commands.

Build with PlatformIO in this directory. The USB serial monitor uses 115200 baud for diagnostics.
