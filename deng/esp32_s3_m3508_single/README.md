# Single-board M3508 controller

This standalone ESP32-S3 project controls one M3508 on axis 0 of the DengFOC single-axis board. It uses the same access-point web interface and UART command handling as the dual-board M3508 controller.

## Wiring

| ESP32-S3 | DengFOC single-axis board | Use |
| --- | --- | --- |
| GPIO18 (RX), GPIO17 (TX) | UART | Axis 0 / M3508 |
| GND | GND | Common ground |

Connect the board's UART.TX to ESP32 GPIO18 (RX), and UART.RX to ESP32 GPIO17 (TX).

## Build and connect

Copy `include/wifi_config.example.h` to `include/wifi_config.h` and set your own 8–63 byte AP password. Keep the local header out of Git. Run `pio run` from this directory.

## Web control

Connect to Wi-Fi `DengFOC-M3508-Single` using the password from your local config. Open the gateway address shown in the USB serial monitor.

The page reports state, errors, encoder feedback, and Iq. It supports velocity and position control, stop to IDLE, error clearing, and saving configuration.

The ESP32 sets `axis0.motor.config.current_lim` to 10 A in RAM while IDLE. It retries up to ten times at startup and checks again before each velocity or position mode entry. If it cannot confirm 10 A, it does not request closed loop. Boot sends no motion or flash save commands.

USB `PROBE` reads state, configured limit, effective limit, hardware current ceiling, torque limit and torque constant. Check the effective limit during closed loop because its cached value can be stale in IDLE.

Build with PlatformIO in this directory. The USB serial monitor uses 115200 baud for diagnostics.
