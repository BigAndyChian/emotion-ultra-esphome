# eMotion Ultra ESPHome Firmware

Self-contained open-source firmware for **eMotion Ultra** (**ESP32-S3 / 16 MB QIO Flash / 2 MB Quad PSRAM**), built on **ESP-IDF v6.0.2** and **ESPHome (2026.10.0)**. It integrates ESPHome Native API (`6053` with dynamic Noise encryption key provisioning), Home Assistant MQTT Discovery bridge (`/mqtt` web UI + optional TLS), Bluetooth Proxy (`esp32_ble_tracker` + 3 `BluetoothConnection` slots), IR transceiver/learning (`ir_app`), 60 GHz mmWave presence radar (`ADTM6101PJDM41P02` over UART2 + optional SPI point-cloud streaming), ambient light sensing (`OPT3004`), user button, RGB status LED, Improv BLE & Serial Improv, Captive Portal, and Web/URL OTA.

> All Matter, Zigbee, and proprietary cloud dependencies have been removed, and every local component and ESPHome runtime file is bundled in-tree.

![eMotion Ultra Hardware Overview](./doc/Hardware%20Overview.png)

---

## 1. Hardware & Documentation

- **Hardware Baseline & Full Pinout**: [doc/hardware_pinout.md](./doc/hardware_pinout.md)
- **Firmware Pin Definitions**: [components/board_pins/board_pins.h](./components/board_pins/board_pins.h)
- **60 GHz Radar Protocol Reference**: [doc/andar_tinyframe_protocol.md](./doc/andar_tinyframe_protocol.md)
- **Datasheets & Reference Manuals**:
  - Main MCU (`U4`): [doc/esp32-s3](./doc/esp32-s3) (`ESP32-S3-WROOM-1` datasheet & TRM)
  - Ambient Light Sensor (`U3`): [doc/opt3004.pdf](./doc/opt3004.pdf) (`OPT3004`, I2C0 `0x44`)

### Key Hardware Constraints

- **Flash**: **16 MB QIO Flash** (`80 MHz`, dual-OTA partition layout in [partitions.csv](./partitions.csv)).
- **PSRAM**: **2 MB Quad PSRAM** (`80 MHz`, external memory enabled for heap/buffers). Because Quad SPI PSRAM is used (not Octal), `GPIO35`–`GPIO37` are free and drive the common-cathode RGB status LED.
- **USB & Legacy SHTxx Pins (`GPIO19` / `GPIO20`)**: Wired directly to Micro-USB `P1` (`USB Serial/JTAG`). When no USB host is attached at boot, [emotion_sensors.cpp](./components/emotion_sensors/emotion_sensors.cpp) runs a one-time probe for an optional SHTxx sensor and immediately releases `GPIO19`/`GPIO20` back to USB Serial/JTAG if none is found.

---

## 2. Repository Layout & Subsystems

The board-specific hardware/entity layer stays in `components/`, while reusable drivers, protocols, and bridges are maintained in the separate [linknlink-dev-components](https://github.com/BigAndyChian/linknlink-dev-components) repository mounted as a Git Submodule at `linknlink-dev-components/`:

```text
emotion_ultra_esphome/
├── CMakeLists.txt                  # Top-level ESP-IDF config (includes EXTRA_COMPONENT_DIRS)
├── partitions.csv                  # 16 MB Flash dual-OTA partition table (ota_0/ota_1: 4 MB each)
├── sdkconfig.defaults              # Default build config (ESP32-S3, 16 MB QIO Flash, 2 MB Quad PSRAM)
├── dependencies.lock               # Locked ESP-IDF Component Registry dependencies
├── doc/                            # Pinout, radar TinyFrame protocol, and datasheets
├── main/                           # App entry, ESPHome bridge, URL/Manifest OTA, Serial Improv
├── components/                     # Board-specific components (eMotion Ultra)
│   ├── board_pins/                 # Hardware GPIO definitions
│   └── emotion_sensors/            # ESPHome entity registration, /radar web UI & point-cloud fall detection
└── linknlink-dev-components/       # Git submodule -> BigAndyChian/linknlink-dev-components
    ├── board_input/                # User/reset button driver (GPIO18, active HIGH)
    ├── board_ir/                   # Low-level IR LEDC/RMT & GPIO ISR driver
    ├── board_kv/                   # NVS KV storage wrapper
    ├── board_led/                  # Single RGB status LED driver (GPIO35/36/37)
    ├── board_network/              # Wi-Fi / SNTP helpers
    ├── board_settings/             # Persistent device/MQTT settings
    ├── emotion_event_bus/          # Sensor & UI event bus
    ├── emotion_nvs/                # Sensor NVS layout & radar config storage
    ├── emotion_opt3004/            # OPT3004 ambient light driver (I2C0, 0x44)
    ├── emotion_radar/              # 60 GHz radar UART2 + optional SPI driver & embedded radar.bin
    ├── emotion_shtxx/              # Optional SHTxx soft-I2C driver with USB-JTAG release
    ├── esphome_runtime/            # Self-contained ESPHome runtime & reference custom patch
    ├── gw_helper/                  # Entity configuration helpers
    ├── ha_mqtt/                    # Home Assistant MQTT Discovery bridge & /mqtt web UI
    ├── ha_mqtt_transport/          # MQTT transport wrapper (supports TLS/MQTTS)
    ├── ir_app/                     # IR proxy, built-in AC protocols, and generic IR learning
    ├── psram_ringbuf/              # PSRAM-backed ring buffer
    ├── sensor_entities/            # Button & network diagnostic entities
    ├── system_diagnostics/         # System diagnostics helpers
    └── url_ota/                    # HTTP/HTTPS URL OTA backend
```

### Subsystem Highlights

- **ESPHome Native API & Dynamic Encryption Key**:
  - Built with `USE_API_NOISE` enabled and no hardcoded PSK (`USE_API_NOISE_PSK_FROM_YAML` disabled), advertising `api_provisioning=zero-psk` over mDNS when unprovisioned so Home Assistant generates and provisions the encryption key automatically into NVS.
  - Exposes a **Reset ESPHome Encryption Key** button ([main/app_bridge.cpp](./main/app_bridge.cpp)) to clear the provisioned Noise PSK without wiping Wi-Fi credentials.
- **60 GHz mmWave Radar (`linknlink-dev-components/emotion_radar/`)**:
  - **UART2 (`GPIO6` TX / `GPIO7` RX, `115200 bps`, power switch on `GPIO5`)**: Handles presence (`0x0A0A`), tracked targets (`0x0A04`), 4-zone grid occupancy, NVS config sync, and automatic boot-time XMODEM-CRC16 upgrades using embedded [firmware/radar.bin](./linknlink-dev-components/emotion_radar/firmware/radar.bin) (see [firmware/README.md](./linknlink-dev-components/emotion_radar/firmware/README.md)).
  - **SPI2 Point-Cloud Receiver (`GPIO10`–`GPIO14`) & Fall Detection**: Enabled by default (`CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD=y` in [sdkconfig.defaults](./sdkconfig.defaults)). UART2 stays active for presence/targets/zones/config/OTA while the firmware enables `0x0A08` streaming over SPI2 Slave. Point-cloud frames feed a self-contained rule-based **fall detector** ([emotion_fall_core.cpp](./components/emotion_sensors/emotion_fall_core.cpp), [emotion_fall_detect.cpp](./components/emotion_sensors/emotion_fall_detect.cpp)): the radar callback only copies each frame into a preallocated 3-slot mailbox, and a low-priority `radar_fall` task (priority 1, 4 KB stack) performs clustering, multi-target tracking, the fall state machine, and publishes results through ESPHome entities. See [§5](#spi-point-cloud--fall-detection) for details; set `CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD=n` to disable both the receiver and the fall detector (the firmware still builds, without the fall entities).
- **Home Assistant MQTT Bridge & Web Config (`linknlink-dev-components/ha_mqtt/`)**:
  - Automatically publishes ESPHome entities to Home Assistant via MQTT Discovery and exposes a configuration page at `/mqtt` (broker, credentials, and optional TLS CA certificate).
- **Infrared, Improv BLE & Bluetooth Proxy (`linknlink-dev-components/ir_app/`, `main/main.cpp`)**:
  - Provides ESPHome IR Transmitter/Receiver proxy, dynamic AC protocol entities, local IR key learning, **Improv BLE** Wi-Fi provisioning (advertising as `emotion-ultra-<4-hex>`, with Bluetooth Proxy continuous scanning automatically gated until Wi-Fi is connected and provisioning finishes), and ESPHome Bluetooth Proxy (`esp32_ble_tracker` + 3 `BluetoothConnection` slots).

---

## 3. Dependency Version Baseline

| Dependency | Upstream / Source | Version | Purpose & Notes |
| :--- | :--- | :--- | :--- |
| **ESP-IDF** | [espressif/esp-idf](https://github.com/espressif/esp-idf.git) | **`v6.0.2`** (v6.0.x) | Target chip `esp32s3` |
| **Toolchain** | Espressif Tools | `xtensa-esp-elf 15.2.0` (`esp-15.2.0_20251204`) | Installed automatically by ESP-IDF setup |
| **ESPHome Runtime** | Submodule (`linknlink-dev-components`) | **`2026.10.0`** | Integrated under [linknlink-dev-components/esphome_runtime/](./linknlink-dev-components/esphome_runtime) (reference diff: [esphome_2026.10.0_custom_modifications.patch](./linknlink-dev-components/esphome_runtime/esphome_2026.10.0_custom_modifications.patch)) |
| **Managed Components** | Espressif Component Registry | See [dependencies.lock](./dependencies.lock) | Automatically fetched on first `idf.py build` (`arduinojson`, `cjson`, `mdns`, `mqtt`, `esp-nn`, `esp-tflite-micro`, `esp-micro-speech-features`, `multipart-parser`) |

---

## 4. Cross-Platform Development Setup

### Option A: Windows

> [!IMPORTANT]
> **Windows `MAX_PATH` Limit & Submodules**: Because `linknlink-dev-components/esphome_runtime` has deeply nested directories, enable Git long paths **before** cloning and always clone with `--recurse-submodules` into a short path (e.g., `C:\src\emotion-ultra-esphome`).

1. Install **ESP-IDF v6.0.x** (`v6.0.2` verified, target `esp32s3`) using [ESP-IDF Installation Manager (EIM)](https://dl.espressif.com/dl/eim/) or the offline installer.
2. Clone the repository with its component submodule in **Git Bash** or **PowerShell**:
   ```powershell
   git config --global core.longpaths true
   mkdir C:\src
   cd C:\src
   git clone --recurse-submodules https://github.com/BigAndyChian/emotion-ultra-esphome.git
   ```
3. Open **ESP-IDF PowerShell / CMD**, set target, and build:
   ```powershell
   cd C:\src\emotion-ultra-esphome
   idf.py set-target esp32s3
   idf.py build
   idf.py -p COMx flash monitor
   ```

### Option B: Linux (Ubuntu / Debian)

```bash
# 1. Install dependencies & ESP-IDF v6.0.2
sudo apt-get update
sudo apt-get install -y git wget flex bison gperf python3 python3-pip python3-venv \
                        cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
mkdir -p ~/esp && cd ~/esp
git clone -b v6.0.2 --recursive https://github.com/espressif/esp-idf.git
cd ~/esp/esp-idf && ./install.sh esp32s3

# 2. Clone (with submodule) & build
git clone --recurse-submodules https://github.com/BigAndyChian/emotion-ultra-esphome.git
cd emotion-ultra-esphome
source ~/esp/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

> Add your user to `dialout` if needed for serial access: `sudo usermod -aG dialout $USER`.

### Option C: macOS (Apple Silicon / Intel)

```bash
# 1. Install tools & ESP-IDF v6.0.2
brew install cmake ninja dfu-util
mkdir -p ~/esp && cd ~/esp
git clone -b v6.0.2 --recursive https://github.com/espressif/esp-idf.git
cd ~/esp/esp-idf && ./install.sh esp32s3

# 2. Clone (with submodule) & build
git clone --recurse-submodules https://github.com/BigAndyChian/emotion-ultra-esphome.git
cd emotion-ultra-esphome
source ~/esp/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/tty.usbmodem* flash monitor
```

> If you cloned without `--recurse-submodules`, run `git submodule update --init --recursive` inside the repository root before building.

### VS Code ESP-IDF Extension

1. Open the `emotion_ultra_esphome` root folder in VS Code.
2. Run `ESP-IDF: Select Current ESP-IDF Version` from the Command Palette (`Ctrl+Shift+P` / `Cmd+Shift+P`) and select your **ESP-IDF v6.0.x** installation.
3. `.vscode/`, `build/`, `managed_components/`, `sdkconfig`, and `doc/temp/` are ignored in [.gitignore](./.gitignore).

---

## 5. Building, Configuration & Flashing

### SPI Point-Cloud & Fall Detection

SPI `0x0A08` point-cloud reception from the 60 GHz radar (`CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD`) is **enabled by default** in [sdkconfig.defaults](./sdkconfig.defaults) and drives the point-cloud fall detector:

- Toggle via `idf.py menuconfig` → **`eMotion radar`** → **`Enable SPI point-cloud receiver (0x0A08)`**, or edit `CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD` in [sdkconfig.defaults](./sdkconfig.defaults). When set to `n`, `EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD` is `0`: the SPI receiver is not started, the fall detector code compiles to stubs, and the fall entities below are not registered (existing radar entities and UART2 behavior are unchanged).
- **Resources**: the SPI receiver uses about 30 KB internal DMA-capable RAM (`3 × 10 KB` chunks) plus a 2 KB parser buffer and ~32 KB PSRAM stream buffer/parse queue; the fall detector adds ~8 KB in PSRAM for the 3 frame slots (`3 × 128` points) and ~4 KB for the detector state (falls back to internal heap if PSRAM allocation fails). The `radar_fall` task sleeps on a task notification and wakes per frame (or every 100 ms while idle). Enabling `0x0A08` streaming also slightly increases radar power consumption; UART2 control/OTA, presence/target/zone entities, pins and OTA are unaffected.
- **Algorithm** (single-file portable core, [emotion_fall_core.h](./components/emotion_sensors/emotion_fall_core.h) / [emotion_fall_core.cpp](./components/emotion_sensors/emotion_fall_core.cpp)):
  1. Valid points (finite, within ±10 m horizontally and ±6 m vertically) are grouped by `cluster_id`; clusters with fewer than 3 points are dropped and the rest are sorted by point count. Up to 3 tracks are associated by nearest horizontal centroid (gate 1.2 m), so one person falling can be detected while another person remains upright.
  2. Each track keeps ~4 s of samples (100 ms interval) with centroid (x/y/z) and vertical span. A **fall candidate** starts when a recent upright reference exists (within 2.5 s, `z_span ≥ 0.65 m`), the centroid dropped by at least `0.45 m`, and the cluster is flat (`z_span ≤ 0.55 m` and `≤ 80 %` of the reference span).
  3. The candidate is **confirmed** after staying lying for at least `1.5 s` with the centroid settled (3D centroid displacement ≤ `0.20 m` over the last `0.8 s` of history). Confirmation latches the alarm and triggers the `Radar Fall Event` (`fall`) once.
  4. The latched alarm auto-clears after the subject is upright again (`z_span ≥ 0.65 m` and centroid risen ≥ `0.35 m` above the fallen centroid) continuously for `3.0 s`, or immediately via the `Radar Clear Fall Alarm` button. After a manual clear the subject must be seen upright before a new fall can be raised. If the confirmed subject disappears from the point cloud for more than `3.0 s`, the alarm stays latched and requires a manual clear.
- **Tunables & limits**: all thresholds live in `emotion_fall::Config` in [emotion_fall_core.h](./components/emotion_sensors/emotion_fall_core.h) (no runtime tuning entities yet). The detector is rule-based and intended for a single dominant person per cluster; beds/sofas or crouching near the floor may need threshold tuning, and `dop_idx` is not used as a physical velocity. Validate on-device before relying on it for safety alerts.

Fall-detection entities (all prefixed `radar_`, registered only when `CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD=y`):

| Entity | Type | Object ID | Notes |
| --- | --- | --- | --- |
| Radar Fall Detected | `binary_sensor` | `radar_fall_detected` | `device_class: safety`; latched alarm state |
| Radar Fall State | `text_sensor` (diagnostic) | `radar_fall_state` | `No Person` / `Monitoring` / `Fall Candidate` / `Fall Confirmed` |
| Radar Fall Event | `event` | `radar_fall_event` | Event type `fall`, triggered once when a fall is confirmed |
| Radar Clear Fall Alarm | `button` (config) | `radar_clear_fall_alarm` | Manually clears a latched alarm |
| Radar Point Count | `sensor` (diagnostic) | `radar_point_count` | Points in the latest `0x0A08` frame |
| Radar Point Cloud FPS | `sensor` (diagnostic) | `radar_point_cloud_fps` | Measured point-cloud frame rate (0 when no frames for >2 s) |

**Fall-debug web endpoints** (registered on the active web server by [emotion_fall_web.cpp](./components/emotion_sensors/emotion_fall_web.cpp), point-cloud build only):

| Endpoint | Method | Purpose |
| --- | --- | --- |
| `/pointcloud` | `GET` | Latest raw `0x0A08` frame as JSON: `seq`, `ts_ms`, `count`, `tracks`, `state`, `alarm`, `fps`, and `points` as `[x,y,z,dop_idx,cluster_id]` up to 128 points |
| `/fall/config` | `GET` / `POST` | Read runtime thresholds (`emotion_fall::Config` fields); `POST` accepts form-urlencoded fields, `reset=1` restores defaults. The detector task applies new values before the next frame without a reboot |
| `/fall/clear` | `POST` | Clears a latched fall alarm (same action as the `Radar Clear Fall Alarm` button) |

### Host Tests

The portable fall-detector core has no ESP dependencies and can be tested on a host (no ESP-IDF required). GitHub Actions runs the same checks in [.github/workflows/host-tests.yml](./.github/workflows/host-tests.yml) on every push/PR to `main`:

```bash
g++ -std=c++17 -O1 -g -Wall -Wextra -Werror \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I components/emotion_sensors \
    tools/host_tests/emotion_fall_core_test.cpp \
    components/emotion_sensors/emotion_fall_core.cpp \
    -o /tmp/emotion_fall_core_test && /tmp/emotion_fall_core_test
```

- [tools/host_tests/emotion_fall_core_test.cpp](./tools/host_tests/emotion_fall_core_test.cpp) covers clustering, upright→fall→recovery, sitting/brief-lying/moving false-positive cases, multi-person tracking, manual clear/re-arm, stale-track expiry, gaps and a randomized fuzz loop.
- [tools/host_tests/esp_stubs](./tools/host_tests/esp_stubs) holds minimal ESP-IDF/FreeRTOS headers used only to compile-check `emotion_fall_detect.cpp` with `EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD=1` and `=0`.

### Build Artifacts & Partition Offsets

- **Flash parameters**: `--flash-mode dio --flash-freq 80m --flash-size 16MB` (application QIO per `sdkconfig.defaults`)
- **Key offsets** (from [partitions.csv](./partitions.csv)):
  - `0x00000`: `build/bootloader/bootloader.bin`
  - `0x08000`: `build/partition_table/partition-table.bin`
  - `0x20000`: `build/ota_data_initial.bin`
  - `0x30000`: `build/emotion_ultra_esphome.bin`
- **Create a single merged flash image**:
  ```bash
  idf.py merge-bin -o merged-flash.bin
  ```

> [!CAUTION]
> **Preserve `u_kv_sys` (Factory License & MAC)**:
> - The `u_kv_sys` NVS partition stores the LinknLink factory device **license**, **MAC address** (`mac_set`), and related identity data. **Do not erase `u_kv_sys` (avoid full-chip `erase_flash`)** if you ever intend to flash back to LinknLink stock firmware and reconnect to the LinknLink cloud.
> - **Migrating from LinknLink stock firmware**: Stock firmware uses a different partition layout where `nvs` ends at `0x16000` and `u_kv_sys` sits at `0x19000` (`0x3000` bytes), whereas [partitions.csv](./partitions.csv) expands `nvs` to `0x10000`–`0x20000` and places `u_kv_sys` at `0x23000` (`0xD000` bytes). Flashing `partition-table.bin` / `merged-flash.bin` (or running `idf.py flash`) over a stock device will cause the new `nvs` partition to overlap and overwrite `0x19000`. Back up the factory `u_kv_sys` partition before flashing a new partition table:
>   ```bash
>   esptool.py -p <PORT> read_flash 0x19000 0x3000 u_kv_sys_backup.bin
>   ```

---

## 6. Wi-Fi Provisioning & Device Configuration

Before the device is connected to Wi-Fi, you can provision Wi-Fi credentials via **Improv BLE** or the fallback **SoftAP Captive Portal**:

- **BLE Advertising Name (Improv BLE)**: `emotion-ultra-<4-hex>` (where `<4-hex>` is the last 4 lowercase hexadecimal characters of the device MAC address, e.g., `emotion-ultra-a1b2`). Advertising starts immediately on boot when no Wi-Fi credentials are stored, or after a `90 s` Wi-Fi connection timeout.
- **AP Hotspot SSID (SoftAP / Captive Portal)**: `emotion-ultra-<4-hex>` (same MAC suffix, open network with no password). Starts automatically `60 s` after failing to connect to Wi-Fi; connect to the hotspot and open `http://192.168.4.1` (or follow the captive portal redirect) to set Wi-Fi credentials.
- **USB Serial (Improv Serial)**: Also available over USB Serial/JTAG (`115200 bps`) when connected via USB.

Once the device is connected to Wi-Fi, you can configure the 60 GHz radar and Home Assistant MQTT bridge either through the built-in local web pages (port `80`) or via ESPHome / Home Assistant entities.

### 6.1 60 GHz Radar Configuration

- **Web Zone Grid Editor (`http://<device-ip>/radar`)** *(implemented in [emotion_radar_web.cpp](./components/emotion_sensors/emotion_radar_web.cpp))*:
  - Interactive **`10 × 10` spatial grid** (`0.6 m × 0.6 m` per cell; `X: -3.0..+3.0 m` left-to-right, `Y: 0.0..6.0 m` bottom-to-top, with the radar sensor at `(0.0, 0.0)` bottom-center).
  - Select **Zone 1–4** and click or drag across cells to paint/erase detection regions; small colored dots indicate overlapping cells belonging to other zones.
  - Real-time target positions `(x, y)` and per-zone occupancy/target counts are overlaid live from `GET /radar/status`.
  - Configure per-zone **Trigger Delay (`active_duration_seconds`, s)** and **Absence Hold (`duration_seconds`, s; `0` inherits the global `Radar Absence Delay`)**, then click **Save & Apply Zones** (`POST /radar/save`) to persist `detect_grids` into NVS and update `Radar Zone 1..4` / `Radar Zone 1..4 Targets`.
- **ESPHome / Home Assistant Entities** *(implemented in [emotion_sensors.cpp](./components/emotion_sensors/emotion_sensors.cpp))*:
  - `Radar Sensitivity` (`Low` / `Medium` / `High`)
  - `Radar Trigger Speed` (`Low` / `Medium` / `High`)
  - `Radar Install Mode` (`Ceiling` / `Wall`)
  - `Radar Absence Delay` (`0`–`3600 s`)
  - Buttons: `Radar Reset Presence`, `Radar Query Version`
  - Read-only telemetry: `Radar Presence`, `Radar Target Count`, `Radar Zone 1..4`, `Radar Zone 1..4 Targets`, `Radar Target 1..4 X/Y/Z`, and `Radar Firmware` (`3.18.3` embedded in [linknlink-dev-components/emotion_radar/firmware/radar.bin](./linknlink-dev-components/emotion_radar/firmware/radar.bin)).
  - Point-cloud fall detection (enabled by default, see [§5](#spi-point-cloud--fall-detection)): `Radar Fall Detected`, `Radar Fall State`, `Radar Fall Event`, `Radar Clear Fall Alarm`, plus diagnostic `Radar Point Count` and `Radar Point Cloud FPS`. These entities do not reuse or alter any existing entity IDs, and the original UART2 radar entities/OTA continue to work unchanged.

### 6.2 Home Assistant MQTT Bridge Configuration

- **Web MQTT & TLS Page (`http://<device-ip>/mqtt`)** *(implemented in [ha_mqtt_web.cpp](./linknlink-dev-components/ha_mqtt/ha_mqtt_web.cpp))*:
  - Configure **Broker Host / IP**, **Port** (e.g., `1883` for plain TCP or `8883` for MQTTS), optional **Username** and **Password** (password is preserved unless updated or cleared).
  - **TLS / SSL Encryption (`Enable TLS Encryption (MQTTS)`)** with three verification modes:
    - **Skip Certificate Verification**: Recommended for local self-signed brokers or IP-based connections.
    - **System Built-in Public Root CA Bundle**: Recommended for public/cloud brokers (e.g., EMQX, AWS, Let's Encrypt).
    - **Use Custom CA Certificate**: Upload a `.crt` / `.pem` / `.cer` file or paste a PEM CA certificate (`-----BEGIN CERTIFICATE----- ...`).
  - Displays live connection status (`GET /mqtt/status`) and reconnects automatically upon saving.
- **ESPHome / Home Assistant Entities** *(implemented in [ha_mqtt_entities.cpp](./linknlink-dev-components/ha_mqtt/ha_mqtt_entities.cpp))*:
  - Writable fields: `MQTT Broker`, `MQTT Username`, `MQTT Password`, `MQTT Port` (updating any field saves to NVS and triggers an immediate reconnect).
  - Status sensors: `MQTT Status` (`binary_sensor`) and `MQTT TLS Mode` (`text_sensor`).
  - Once connected, `ha_mqtt` automatically publishes Home Assistant MQTT Discovery payloads for all ESPHome entities.

---

## 7. License

- The firmware source code in this repository (including the bundled ESPHome C++ runtime in the [linknlink-dev-components](./linknlink-dev-components/esphome_runtime) submodule) is licensed under the **GNU General Public License v3.0 (GPL-3.0)** — see [LICENSE](./LICENSE).
- **Proprietary Radar Binary Notice**: The prebuilt radar firmware binary image ([linknlink-dev-components/emotion_radar/firmware/radar.bin](./linknlink-dev-components/emotion_radar/firmware/radar.bin), Andar ADT6101P `v3.18.3`) is copyright of the radar chip vendor and is **not included under the GPL-3.0 open-source license**.
