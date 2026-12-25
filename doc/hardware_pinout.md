# eMotion Ultra Hardware Pinout & Module Connections

This document describes the hardware pin assignments for the **eMotion Ultra** board (`ESP32-S3`, 16 MB Flash, 2 MB Quad PSRAM) and maps every ESP32-S3 module pin to its connected peripheral module, electrical characteristics, and firmware macro in [board_pins.h](file:///Users/linknlink/dev/projects/emotion_ultra_esphome/components/board_pins/board_pins.h).

---

## 1. System & Power Architecture

- **MCU Module (`U4`)**: `ESP32-S3-WROOM-1` (production build uses **16 MB QIO Flash** + **2 MB Quad PSRAM**; note that the schematic symbol label reads `ESP32-S3-WROOM-1-N8R2`, while Quad PSRAM keeps `GPIO35`–`GPIO37` free for GPIO use).
- **Power Input (`P1`)**: Micro-USB `5V` → fuse `F1` (`nSMD075`) & TVS `D1` (`SMAJ5.0A`) → `5VF`.
- **Dual 3.3 V LDO Rails**:
  - `U5` (`LD1117-3.3V-1A`): `5VF` → `3V3` (powers `U4` ESP32-S3, `U2` IR receiver, `U3` OPT3004, `S1` button, and pull-up resistors).
  - `U1` (`AMS1117-3.3V-1.8A`): `5VF` → `3V3-RD` (dedicated rail for radar modules `M3` / `M1`).

---

## 2. ESP32-S3 (`U4`) Complete Pin Mapping

| U4 Pin | ESP32-S3 Signal | Schematic Net | Connected Module / Circuit | Electrical Notes | Firmware Macro |
|---:|---|---|---|---|---|
| 1 | `GND` | `GND` | Ground | Common system ground | — |
| 2 | `3V3` | `3V3` | `U5` (`LD1117-3.3V`) output | 3.3 V power rail (`C4` 10 µF, `C7` 0.1 µF) | — |
| 3 | `EN` | `EN` | Chip enable RC reset | `R23` 10 kΩ pull-up to `3V3`, `C8` 1 µF to `GND` | — |
| 4 | `IO4` | — | Not connected | — | — |
| 5 | `IO5` | `Radar Power Control` | `Q3` (`CJ2312`) low-side MOSFET gate | `R3` 1 kΩ series, `R19` 5.1 kΩ pull-down; **Active HIGH** switches `GND0` (`R20` 0 Ω bypass option) | `BOARD_PIN_RADAR_PWR` |
| 6 | `IO6` | `Rardar TX` | `M3` (`ADTM6101`) Pin 16 `USART0_RX` / `M1` (`24G`) Pin 2 `RXD` + TP `RADAR_TXD1` | UART2 TX, 115200 bps | `BOARD_PIN_RADAR_UART_TX` |
| 7 | `IO7` | `Rardar RX` | `M3` (`ADTM6101`) Pin 17 `USART0_TX` / `M1` (`24G`) Pin 3 `TXD` + TP `RADAR_RXD1` | UART2 RX, 115200 bps | `BOARD_PIN_RADAR_UART_RX` |
| 8 | `IO15` | `RECEIVE` | `U2` (`CHQD-H` IR receiver) Pin 1 `IR` + TP `RECEIVE` | `R7` 10 kΩ pull-up to `3V3` | `BOARD_PIN_IR_RECEIVE` |
| 9 | `IO16` | `SCL` | `U3` (`OPT3004`) Pin 4 `SCL` | I2C0 clock (100 kHz), `R16` 10 kΩ pull-up to `3V3` | `BOARD_PIN_OPT3004_SCL` |
| 10 | `IO17` | `SDA` | `U3` (`OPT3004`) Pin 6 `SDA` | I2C0 data (100 kHz), `R18` 10 kΩ pull-up to `3V3` | `BOARD_PIN_OPT3004_SDA` |
| 11 | `IO18` | `KEY` | `S1` user/reset push-button | `S1` shorts to `3V3`, `R5` 10 kΩ pull-down, `C6` 0.1 µF; **Active HIGH** | `BOARD_PIN_KEY1` |
| 12 | `IO8` | — | Not connected | — | — |
| 13 | `IO19` | `USB D-` | `P1` Micro-USB Pin 3 `D-` + TP `USB_D-` | USB Serial/JTAG D- (also probed once at boot if no USB host for legacy SHTxx `SDA`, then released) | `BOARD_PIN_SHTXX_SDA` |
| 14 | `IO20` | `USB D+` | `P1` Micro-USB Pin 2 `D+` + TP `USB_D+` | USB Serial/JTAG D+ (also probed once at boot if no USB host for legacy SHTxx `SCL`, then released) | `BOARD_PIN_SHTXX_SCL` |
| 15 | `IO3` | — | Not connected | — | — |
| 16 | `IO46` | `BOOT2` | Test point `BOOT2` | Boot strapping pin | — |
| 17 | `IO9` | `SENDING` | `Q2` (`CJ2312`) MOSFET gate → 4× IR LEDs (`D5/D7/D9/D11`) + TP `SENDING` | `R10` 1 kΩ series, `R11` 10 kΩ pull-down; **Active HIGH** | `BOARD_PIN_IR_SEND` |
| 18 | `IO10` | `CS` | `M3` (`ADTM6101`) Pin 27 `CS` + TP `CS` | Optional SPI2 Slave chip-select input (ESP32-S3 native FSPICS0) | `BOARD_PIN_RADAR_SPI_CS` |
| 19 | `IO11` | `MOSI` | `M3` (`ADTM6101`) Pin 26 `MOSI` + TP `MOSI` | Optional SPI2 Slave data input (from radar master) | `BOARD_PIN_RADAR_SPI_MOSI` |
| 20 | `IO12` | `CLK` | `M3` (`ADTM6101`) Pin 25 `CLK` + TP `CLK` | Optional SPI2 Slave clock input | `BOARD_PIN_RADAR_SPI_CLK` |
| 21 | `IO13` | `MISO` | `M3` (`ADTM6101`) Pin 28 `MISO` + TP `MISO` | Optional SPI2 MISO (unused in RX-only point-cloud mode) | `BOARD_PIN_RADAR_SPI_MISO` |
| 22 | `IO14` | `P29` | `M3` (`ADTM6101`) Pin 24 `P29` + TP `P29` | Optional radar SPI handshake/status line (configured as input) | `BOARD_PIN_RADAR_SPI_P29` |
| 23 | `IO21` | — | Not connected | — | — |
| 24 | `IO47` | — | Not connected | — | — |
| 25 | `IO48` | — | Not connected | — | — |
| 26 | `IO45` | — | Not connected | — | — |
| 27 | `IO0` | `BOOT1` | Test point `BOOT1` | Download mode strapping pin | — |
| 28 | `IO35` | `RED_1` | `LED2` (`LED_RGB` common cathode) Pin 1 `R` | `R4` 1 kΩ series; **Active HIGH** (available because Quad PSRAM is used) | `BOARD_PIN_LED_RED` |
| 29 | `IO36` | `GREEN_1` | `LED2` (`LED_RGB` common cathode) Pin 2 `G` | `R22` 1 kΩ series; **Active HIGH** | `BOARD_PIN_LED_GREEN` |
| 30 | `IO37` | `BLUE_1` | `LED2` (`LED_RGB` common cathode) Pin 3 `B` | `R21` 1 kΩ series; **Active HIGH** | `BOARD_PIN_LED_BLUE` |
| 31–35 | `IO38`–`IO42` | — | Not connected | — | — |
| 36 | `RXD0` | `RXD0` | Test point `RXD0` | `GPIO44` UART0 RX test point | — |
| 37 | `TXD0` | `TXD0` | Test point `TXD0` | `GPIO43` UART0 TX test point | — |
| 38–39 | `IO2`, `IO1` | — | Not connected | — | — |
| 40–41 | `GND` | `GND` | Ground | Thermal pad and ground pins | — |

---

## 3. Peripheral Module Details

### 3.1 60 GHz / 24 GHz mmWave Radar (`M3: ADTM6101PJDM41P02` / `M1: 24G`)

- **Power Control (`GPIO5`)**: Drives low-side MOSFET `Q3` (`CJ2312`) switching the radar module ground return `GND0`. Set `GPIO5 = 1` to power on the radar and `GPIO5 = 0` to power-cycle it (required after XMODEM firmware updates).
- **UART2 (`GPIO6` TX, `GPIO7` RX)**: Primary control and data interface at `115200 bps`, used for:
  - Target coordinates (`0x0A04`), zone occupancy (`0x0A0A`), configuration sync, version queries (`0xFFFF`), and XMODEM firmware updates (`0x3000`).
- **SPI Point-Cloud Interface (`GPIO10`–`GPIO14`, Optional)**:
  - The radar module (`M3`) acts as **SPI Master** and the ESP32-S3 acts as **SPI2 Slave** (Mode 0, unidirectional receive on `MOSI` = `GPIO11`, `CLK` = `GPIO12`, `CS` = `GPIO10`; `P29` = `GPIO14` configured as input).
  - Controlled by Kconfig `CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD` (in [Kconfig](file:///Users/linknlink/dev/projects/emotion_ultra_esphome/components/emotion_radar/Kconfig)) and macro `EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD` (in [emotion_radar.h](file:///Users/linknlink/dev/projects/emotion_ultra_esphome/components/emotion_radar/emotion_radar.h)), **disabled (`n` / `0`) by default**.
  - When enabled, UART2 remains active for radar control/OTA and sends `0x0207` + `0x0201 (0x06)` to start `0x0A08` point-cloud streaming over SPI. Developers can consume raw point-cloud frames by registering a callback via `emotion_radar_register_point_cloud_callback()`.

### 3.2 Ambient Light Sensor (`U3: OPT3004`)

- Connected to I2C0 (`GPIO16` `SCL`, `GPIO17` `SDA`) with 10 kΩ pull-ups (`R16`, `R18`) to `3V3`.
- `ADDR` (Pin 2) is tied to `GND`, fixing the I2C 7-bit address at **`0x44`**.
- `INT` (Pin 5, net `INT_LIGHT`) has a 10 kΩ pull-up (`R17`) and is not routed to the ESP32-S3; the driver polls `OPT3004` at 100 kHz.

### 3.3 Infrared Transceiver (`Q2` + `D5/D7/D9/D11`, `U2: CHQD-H`)

- **IR TX (`GPIO9`)**: Drives `Q2` (`CJ2312`) to switch two parallel strings of two IR LEDs (`D9+D5` and `D7+D11`, each with a `1 Ω` `1206` resistor `R13`/`R15`) powered from `5VF`. Driven via LEDC/RMT with active-high logic (idle LOW).
- **IR RX (`GPIO15`)**: Connected to `U2` (`CHQD-H`) Pin 1 (`IR`) with a 10 kΩ pull-up (`R7`) to `3V3` and RC supply filtering (`R8` 100 Ω, `C9` 0.1 µF, `C10` 10 µF).

### 3.4 Button (`S1`), Status LED (`LED2`), and USB (`P1`)

- **Button (`GPIO18`)**: `S1` pulls `GPIO18` to `3V3` when pressed (`R5` 10 kΩ pull-down to `GND`). Holding for 5 seconds triggers factory reset.
- **RGB LED (`GPIO35`/`GPIO36`/`GPIO37`)**: Common-cathode `LED2` with 1 kΩ current-limiting resistors (`R4`, `R22`, `R21`); active HIGH.
- **USB (`GPIO19`/`GPIO20`)**: Directly wired to Micro-USB `P1` (`D-`/`D+`) for ESP32-S3 USB Serial/JTAG console and flashing. There is no `SHTxx` sensor populated on this hardware revision; if no USB host is attached at boot, the firmware performs a one-time I2C probe and then resets `GPIO19`/`GPIO20` back to USB Serial/JTAG.
