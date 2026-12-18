# Four M2006 motor controller

This project runs on the ESP32-S3 that controls the two DengFOC dual-axis boards. It now controls only the four M2006 motors over UART; SPI bridge code for the M3508 boards has been removed.

## Wiring

| ESP32-S3 | Board | Use |
| --- | --- | --- |
| GPIO16 (RX), GPIO15 (TX) | Board A UART | M2006-1 / M2006-2 on axes 0 / 1 |
| GPIO17 (RX), GPIO18 (TX) | Board B UART | M2006-3 / M2006-4 on axes 0 / 1 |
| GND | Both boards | Common ground |

## Build and connect

Copy `include/wifi_config.example.h` to `include/wifi_config.h` and set your own 8–63 byte AP password. Keep the local header out of Git. Run `pio run` from this directory.

## Web control

Connect to Wi-Fi `DengFOC-4xM2006` using the password from your local config. Open the gateway address shown in the USB serial monitor.

The page shows state, errors, encoder feedback, and measured/set Iq. Each motor supports velocity or position closed loop, target updates, stop to IDLE, and error clearing. Saving either board requires both of its axes to be IDLE. Boot only starts UART and the Wi-Fi access point; it sends no motor motion or configuration commands.

Build with PlatformIO in this directory. The serial monitor uses 115200 baud for ESP32 diagnostics.
