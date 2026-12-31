# Heater RX

An experimental ESP32 monitor for observing parking heater traffic on a bench. It listens to an existing exchange, so a silent bus yields no readings. The display distinguishes missing observations from a measured zero. A CAN identifier alone cannot confirm heater identity or combustion.

## Try it without hardware

Run `sh test.sh` from the repository root on Linux with a C++17 compiler. The 41 checks exercise frame parsing, ISO-TP sequencing, timeout handling and rejection of corrupt data. For example, the Evo fixture yields 13.470 V and a raw pump value of 54/200. Breaking the checksum must cause rejection.

## Firmware

Run `pio run` with PlatformIO Core. The target is an ESP32 DevKit with an ST7789 240 × 320 screen. This RC116 derivative uses the built-in Adafruit GFX font and an English interface. Hardware compatibility and the modified firmware build still need verification.

Select a profile with UP/DOWN and OK or type a command followed by a newline at 115200 baud. BACK exits the session.

| Command | Interface | Observation |
| --- | --- | --- |
| ACT8 / ACT16 | MCP2515, 125 kbit/s, 8 / 16 MHz crystal | Two extended IDs within 10 seconds, a candidate match only |
| AIR | TWAI, 500 kbit/s | Airtronic 2/3 controller, status and heartbeat IDs |
| D2 | TWAI, 500 kbit/s | EasyStart Pro controller IDs and first byte |
| S3 | TWAI, 500 kbit/s | Selected S3 B2L values from another tester's UDS session |
| EVO | UART2 RX, 2400 8E1 | One Thermo Top Evo 5 response group |

## Board connections

| Peripheral | ESP32 GPIO |
| --- | --- |
| ST7789 | SCLK 18, MOSI 23, CS 5, DC 2, RST 4 |
| Buttons to ground | UP 32, DOWN 33, OK 25, BACK 26 |
| TWAI | RX 22, TX pin 21 reserved |
| MCP2515 | Shared SPI, MISO 19, CS 14 |
| W-Bus receiver | RX 35, GPIO 27 unused |

Use appropriate bus transceivers and 3.3 V compatible logic. Keep vehicle bus voltages off ESP32 pins. The monitor provides no heater control or safety interlock.

## Validation and feedback

For a decoder issue, include the profile, controller variant, bus speed, expected value and a minimal anonymized sample you have permission to share. Remove identifiers and location data. Add a regression case for any new interpretation.

Protocol references for [S3](https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/uds-diagnostics.md) and [Evo](https://www.mikrocontroller.net/topic/67006?page=2#6923590) are recorded in the decoder. This project is independent of the equipment manufacturers.
