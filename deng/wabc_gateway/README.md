# WABC wireless gateway firmware

This directory contains a complete Arduino-ESP32 firmware set for a
**PC → W gateway → A/B/C nodes → DengFOC driver boards** system. The nodes keep
the motor control, feedback parsing, and safety checks local; W provides the
SoftAP, web UI, ESP-NOW bridge, telemetry cache, leases, and persistent records.

The firmware is derived from the standalone controllers in this repository:

| Role | Board / motor | Local UART | Control source |
|---|---|---|---|
| `Gateway_W` | ESP32-S3, Wi-Fi SoftAP + web + ESP-NOW | — | new gateway |
| `Node_A` | ESP32-S3 + single-axis board, one M3508 on axis0 | GPIO17 TX / GPIO18 RX | `esp32_s3_m3508_single` |
| `Node_B` | ESP32-S3 + two dual-axis boards, one M2006 per board on local axis1 | UART1 GPIO15/16, UART2 GPIO18/17 | `esp32_s3_n16r8` |
| `Node_C` | ESP32-S3 + dual-axis board, one M3508 on local axis1 | GPIO18 TX / GPIO17 RX | `esp32_s3_n16r8_slave` |

## Features

- **W gateway**: one unified page/API for A, B, and C. Random per-boot HTTP token,
  ESP-NOW peers for all three nodes, independent status/lease/ACK/pending state,
  and application-level RTT/loss probes.
- **A/C**: original single-axis control sequences, velocity/position modes,
  readiness checks, stop/clear/save. A keeps the upstream startup/arming
  10 A current-limit RAM behavior; C never rewrites current limit or PID data.
- **B**: after the single-channel conversion, only local `axis1` on each dual
  board is addressed. `B0` uses `uartA` and `B1` uses `uartB`; local `axis0`
  receives no UART frames. Readiness, mode entry, trajectory `t`, stop, clear,
  save, and PID readback follow the four-axis controller for active axes.
- **Low periodic UART load**: each active axis normally reads four items:
  `current_state`, `axis.error`, one `f` feedback reply (position + velocity),
  and measured Iq. A/C poll every 500 ms; B rotates its two boards every 250 ms.
- **Web UI**: compact no-chart panel showing driver status, node online/loss,
  cumulative position, mode, actual speed/current, and set speed. Mode is held
  after one selection; forward/reverse speed buttons and relative position
  plus/minus buttons are provided, along with per-axis stop, cumulative-position
  reset, reboot driver, and stop-all.
- **Persistent W records**: cumulative position, selected mode, and set speed are
  stored in NVS per axis. A driver/node reboot or position reset starts a new
  raw-position baseline without discarding the accumulated total. W restart
  restores the record; it never automatically re-enables a motor.

## Security and local configuration

Do not use the placeholder credentials or keys in this repository on real
hardware, and do not commit locally generated configuration headers.

For **each** sketch directory (`Gateway_W`, `Node_A`, `Node_B`, `Node_C`):

1. Copy `link_config.example.h` to `link_config.h` and fill in the gateway AP
   interface MAC (`W_AP_MAC`) and the three node STA MAC addresses read from
   your own boards. ESP-NOW uses the SoftAP interface MAC for W, not
   necessarily the chip base MAC.
2. Copy `link_key.example.h` to `link_key.h` and replace all 32 bytes with the
   same random local 32-byte HMAC key on W and every node.

In `Gateway_W` additionally:

3. Copy `gateway_config.example.h` to `gateway_config.h` and set the local
   SoftAP password (8–63 characters).

The three generated headers are ignored by `.gitignore`. Payloads on the
ESP-NOW link are authenticated with a truncated HMAC-SHA256 but are **not
encrypted**; use this firmware only on an isolated bench network.

## Build

The four sketches use the Arduino-ESP32 core (tested with 3.3.12). From the
repository root, for example with `arduino-cli`:

```sh
FQBN='esp32:esp32:esp32s3:FlashSize=16M,FlashMode=qio,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=default'
for sketch in Gateway_W Node_A Node_B Node_C; do
  arduino-cli compile --fqbn "$FQBN" "deng/wabc_gateway/$sketch"
done
```

If a shell/toolchain has trouble with non-ASCII checkout paths, map the
repository to an ASCII drive/directory before compiling.

## Flash and first check

Serial port names can change. Identify each board by its chip MAC rather than
its historical COM number, for example:

```sh
esptool --chip esp32s3 --port COMx --baud 115200 read-mac
```

Use separate, verified boards for W, A, B, and C and keep the wiring/axis
configuration consistent with the table above. On B, both dual boards use
their local `axis1`; do not move both motors to the same board or both connect
to the same UART. The driver boards require their own power and a common GND
with their ESP32-S3 node.

After flashing, join W's SoftAP, open its IP (default `192.168.4.1`), and read
`/api/session` plus `/api/status`. The status must list A, B (two axes), and C.

## Protocol summary

`link_protocol.h` defines a packed 108-byte `LinkPacket`, version 3. W and the
nodes check an HMAC-SHA256 tag truncated to 16 bytes. Packets carry a session
ID, increasing sequence number, logical axis, command/result, raw position,
velocity, measured Iq, error bits, and a position epoch that changes when the
driver feedback is reset/lost.

Normal commands are mode selection, signed velocity target, relative position
delta, stop, clear, save, driver reboot (`sr` with UART down/up confirmation),
PID gain update, lease, probe, and hello. Periodic telemetry is intentionally
minimal. See the source headers for exact field/command values.

## Safety notes

- This is bench-control firmware, not a safety-certified drive. Software stop,
  leases, and watchdog behavior do not replace an independent hardware E-stop,
  correct power design, or mechanical protection.
- Before moving a motor, verify the actual board, UART, axis, encoder, travel,
  load, and current limits. The compact telemetry does not replace commissioning.
- The B firmware sends no bytes to local axis0. However, the DengFOC dual-axis
  firmware still has its own two axis objects/threads; serial-side masking
  cannot stop internal computations for the unused axis. For true zero
  computation that axis must be disabled in the STM32 firmware or hardware.
- Reboot is a board-level `sr`. PID/save/clear support depends on the firmware
  running on the driver board; never assume it matches a particular upstream
  source revision without checking replies.
