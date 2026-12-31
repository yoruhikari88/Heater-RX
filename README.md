![Heater RX](docs/banner.png)

# Heater RX

[Русская версия](README.ru.md) · [Signal map](docs/signals.svg) · [Builds](https://github.com/yoruhikari88/Heater-RX/actions/workflows/check.yml)

Heater RX is an experimental ESP32 bench monitor for Webasto and Eberspächer parking heaters. It shows what a controller or diagnostic tool is already exchanging with the heater. It sends no heater requests, wake-ups, control commands or fault resets.

**What has been checked** — The RC116 project passed a GitHub Actions build and 41 host checks. The tests exercise the decoders with fixtures. Physical interfaces, display and heater variants still need bench verification.

## Choose a profile

Select with UP/DOWN and press OK, or send an uppercase command with a newline over USB serial at 115200 baud. BACK ends the session. A dash means no current value. Observations expire after 10 seconds.

| Command | Target and bus | What the screen can show |
| --- | --- | --- |
| ACT8 / ACT16 | Actros MP2/MP3 · CAN2 125 kbit/s · 8 or 16 MHz MCP2515 crystal | Two extended IDs seen together suggest Air Top 2000 ST. They do not prove identity or combustion. |
| AIR | Airtronic 2/3 · CAN1 500 kbit/s | Controller IDs 054–057 and markers 2C4 / 625 |
| D2 | D2 24 V with EasyStart Pro · CAN1 500 kbit/s | First byte of controller frames 054–057 |
| S3 | Airtronic S3 B2L · CAN1 500 kbit/s | Voltage, pump data, reported flame flag and phase during an external UDS session |
| EVO | Thermo Top Evo 5 · W-Bus 2400 8E1 | Voltage, circulation pump value and state from one WTT response group |

A silent bus produces no readings. For S3 and EVO, use an existing diagnostic exchange. The monitor cannot independently verify combustion.

## Try a sample without a heater

Run `sh test.sh` from the repository root on Linux with a C++17 compiler. The [Evo case](tests_host/rc116_rx_regression.cpp) expects 13.470 V, a pump value of 54/200 and state 0x99. The parser rejects a truncated reply or bad checksum. A successful run ends with `41/41 PASS`.

## Hardware

![Logic connections for the ESP32](docs/signals.svg)

The diagram shows signal order from left to right. CAN1 uses a separate transceiver. CAN2 uses an MCP2515 with its own transceiver. The bidirectional arrow represents local SPI. Use suitable 3.3 V logic interfaces and a W-Bus receiver. Never wire vehicle lines directly to GPIO. Check the actual module pinout, logic levels, supplies and grounding before connecting. This diagram omits power circuitry and bus termination.

## Build and download

1. Open the project root in PlatformIO. Run `pio run -e esp32_st7789_rx35_rc116` to build for ESP32 DevKit.
2. For a first installation, use PlatformIO Upload from the complete project with the board connected over USB and disconnected from the bus.
3. For an automated build, open **Actions → ESP32 Build and Tests**, select a successful run with the artifact step and download **Heater-RX-RC116-…** under **Artifacts**. Extract the ZIP. On Linux, run `sha256sum -c SHA256SUMS.txt` inside it. COMMIT.txt identifies the source revision.

**firmware.bin contains the application only.** It omits the bootloader and partition table. Do not write it at offset 0x0.

## Report a decoding issue

Include the selected profile, controller variant, bus speed, expected and displayed readings, and a minimal anonymized sample you can share. Remove identifiers and location data. For a new interpretation, provide a regression case.

[Board pins](include/BoardPins.h) · [Decoder](src/Rc116Rx.cpp) · [S3 reference](https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/uds-diagnostics.md) · [Evo reference](https://www.mikrocontroller.net/topic/67006?page=2#6923590)

Independent project. Manufacturer names identify the equipment under study.
