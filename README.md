# MagicWand — Orientation-Independent Gesture Control for Home Assistant

Turn everyday home automation into wizardry. **MagicWand** pairs an **ESP32-S3** and **9-DOF BNO085 IMU** with on-device **TensorFlow Lite for Microcontrollers (ESP-NN INT8)** to recognize hand-drawn spells in mid-air and trigger **Home Assistant** automations over Wi-Fi/MQTT—with **no buttons, no grip alignment, and sub-5 ms on-device inference**.

---

## Key Features

* **100% Orientation & Roll Independent:** Pick up the wand at any rotation around the shaft, face any direction in the room, and cast with a wrist flick or full-arm sweep. A mean-aimed, gravity-leveled **64-point, 4-channel 2D tip-trajectory normalizer** (`x_norm, z_norm, dx, dz`) eliminates static/dynamic shaft roll, compass yaw, casting speed, and sweep vigor.
* **Button-Free, False-Trigger Resistant:** Uses BNO085 `ON_TABLE` pickup detection, a 250 ms handheld settling gate, an aiming-cone pitch filter (`-45°` to `+65°`), a minimum 2D angular arc-length check, and a dedicated `negative` ML class with top-1/top-2 margin rejection.
* **Fast On-Device ML:** A compact `[1, 64, 1, 4]` Depthwise-Separable Conv2D model quantized to full-integer **INT8** runs on the ESP32-S3's ESP-NN SIMD kernels in `< 5 ms` using `< 36 KB` of tensor arena.
* **Repeat-Safe Home Assistant Integration:** Auto-discovers as a native Home Assistant **MQTT `event` entity** (`homeassistant/event/magic_wand_001/spell/config`), so casting the same spell twice in a row (e.g., *Lumos* twice to step brightness) triggers automations every time.
* **Zero-Hardcode Wi-Fi Provisioning & True Wake-on-Motion Sleep:** Picking the wand up opens a password-protected **`MagicWand-Setup-XXXX`** captive portal with live SSID scanning whenever it is unconfigured or can't reach its network; a Wi-Fi supervisor connects in a few hundred ms, roams between access points and repairs its own connection ([Wi-Fi Design](docs/wifi_design.md)); pairs `VBUS`-gated ESP32-S3 Auto Light-Sleep (`WIFI_PS_MAX_MODEM`, `listen_interval = 3`), OMGS3 MAX17048 battery sensing, and true **~0.13 mA BNO085 `STABILITY_DETECTOR` Deep Sleep** (`PS0/WAKE` + `HINTN` EXT0 wake) with a cached known-AP table for fast reconnect.

---

## Supported Spell Set

The default firmware and training pipeline target **8 core topologically distinct spells** (plus 2 optional spells and a `negative` non-spell class):

| Enum Index | Spell | 2D Motion | Example Home Assistant Action |
| :---: | :--- | :--- | :--- |
| `0` | `negative` | Pickup, walking, fidgeting, bumps | Ignored (no event fired) |
| `1` | **Lumos** | Straight vertical **UP** | Lights On / Brighten |
| `2` | **Nox** | Straight vertical **DOWN** | Lights Off / Dim |
| `3` | **Avada Kedavra** | **Lightning bolt** | All Off / Shutdown Scene |
| `4` | **Arresto Momentum** | Tall **'M'** | Pause / Stop Media |
| `5` | **Aparecium** | Closed **triangle** | Toggle Room Scene / Lamps |
| `6` | **Expecto Patronum** | Smooth **CCW circle** | Evening / Comfort Scene |
| `7` | **Wingardium Leviosa** | Wave **left to right + downward flick** | Shades Up / Fan / Volume Up |
| `8` | **Expelliarmus** | Crisp **'┐' right-then-down corner** | Lock / Mute / Cancel |
| `9` | *Riddikulus* *(optional)* | Horizontal **flat trough** | Media Play / Skip |
| `10` | *Morsmorde* *(optional)* | Vertical **self-crossing teardrop** | Security / Away Mode |

---

## Hardware & Architecture Overview

* **MCU:** Unexpected Maker **OMGS3** (`ESP32-S3-PICO-1-N8R2`: 8 MB QIO Flash, 2 MB Quad PSRAM, onboard MAX17048G+T10 I2C fuel gauge on `IO8`/`IO9`)
* **IMU:** Adafruit 9-DOF **BNO085** over **3 MHz SPI** (`DI=IO6, SDA=IO5, SCL=IO4, CS=IO10, PS0/WAKE=IO12, RST=IO13, HINTN=IO14`; `100 Hz` Game Rotation Vector + Linear Accel + Calibrated Gyro, on-change Stability Classifier, and ~0.13 mA `SH2_STABILITY_DETECTOR` wake-on-motion Deep Sleep)
* **Firmware:** ESP-IDF v5.5+ / FreeRTOS
  * **Core 1:** BNO08x driver service task ([esp-bno08x-sh2](https://github.com/benpeart/esp-bno08x-sh2), CEVA's SH-2 library over SPI) + `gesture_task` (event-driven IMU segmentation, 64×4 arc-length normalization, zero-copy ping-pong queue, wake-on-motion Deep Sleep) + `inference_task` (TFLite Micro INT8, recognize mode only)
  * **Core 0:** `wifi_mgr` + `wifi_supervisor` (settings, setup portal, connection supervision and roaming), `battery_fg` (OMGS3 MAX17048), `ha_task` (MQTT discovery, diagnostics & events), `wifi_capture_task` (TCP training stream, capture mode only), and event-driven `led_status`

---

## Documentation

| Guide | What It Covers |
| :--- | :--- |
| [**Hardware Design & Power Guide**](docs/hardware_design.md) | OMGS3 pinout, prototype wiring, **complete custom-PCB schematic, netlist & BOM** (BNO086, LP5813 RGB LED driver, haptic, USB-C), LED states, low-power mods and Wake-on-Motion deep sleep. |
| [**PCB Design Prompt**](docs/pcb_design_prompt.md) | Ready-to-paste prompt for having Claude lay out the custom wand PCB (KiCad / EasyEDA Pro). |
| [**Setup & Configuration**](docs/setup_and_configuration.md) | Development machine setup (ESP-IDF, Python venv), the `MagicWand-Setup-XXXX` Wi-Fi setup portal, the guided BNO085 calibration, and the Home Assistant entities, buttons and diagnostics. |
| [**Firmware Updates (OTA)**](docs/ota_updates.md) | Updating a sealed wand over Wi-Fi: uploading a build from the settings page or the PC, signing, automatic rollback. |
| [**Wi-Fi Design**](docs/wifi_design.md) | How the wand connects fast, roams between access points and repairs its own connection; when the setup portal opens; recommended router (UniFi) settings; Home Assistant diagnostics. |
| [**Build & Test Guide**](docs/build_and_test.md) | Building & flashing the ESP32-S3, running the host-side unit tests (normalization, Wi-Fi policy, IMU calibration), and live 2D spell verification (`--verify-only`) before recording training data. |
| [**Guided Data Collection**](docs/data_collection.md) | The self-service, gamified app that collects training and tuning data from family and friends: what is recorded and why, the curriculum, the spell references, and how recordings become training data. Its server runs in Docker on a home server ([collector/README.md](collector/README.md)). |
| [**Training & Deployment Guide**](docs/training_and_deployment.md) | Collecting training data (spells + `negative` class), training and exporting the INT8 model to `main/model.cpp`, switching to live inference mode, and configuring Home Assistant automations. |

---

## Quick Start

1. **Configure your machine & wand:** Follow [Setup & Configuration](docs/setup_and_configuration.md) to install ESP-IDF + Python dependencies, flash the wand, pick it up and join its **`MagicWand-Setup-XXXX`** Wi-Fi (`http://192.168.4.1/`) to pick your Wi-Fi network + capture/MQTT server, and follow the guided BNO085 calibration.
2. **Verify normalization live:** Build and flash in capture mode (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`; it only sends spells to your PC instead of the recognizer, and everything else, including Home Assistant diagnostics, keeps running), then run:
   ```bash
   python data/wifi_capture_gestures.py --verify-only
   ```
   Wave the wand at different angles and speeds to visually confirm your spells draw cleanly on the 2D plane.
3. **Collect data & train:** Record ~30–40 reps per spell (and 2×–3× `negative` samples) with `data/wifi_capture_gestures.py`, then train and export `main/model.cpp`:
   ```bash
   python training/training_script.py --data-dir data/raw
   ```
4. **Deploy to Home Assistant:** Set `#define WAND_CAPTURE_MODE 0` in `main/main.cpp` so spells go to the recognizer, rebuild, flash, and build automations around the auto-discovered `event.magic_wand_spell` entity. The **Calibrate IMU** and **Start WiFi setup** buttons and the wand's diagnostics appear on the same device page. After the first USB flash, update the wand over Wi-Fi ([Firmware Updates](docs/ota_updates.md)).

---

## Project Structure

```text
├── docs/
│   ├── hardware_design.md          # Pinout, prototype wiring, custom-PCB schematic/BOM, power
│   ├── pcb_design_prompt.md        # Prompt for laying out the custom wand PCB
│   ├── setup_and_configuration.md  # Dev machine, Wi-Fi setup portal, IMU calibration, Home Assistant
│   ├── wifi_design.md              # Wi-Fi supervisor design, router settings, HA diagnostics
│   ├── ota_updates.md              # Firmware updates over Wi-Fi: upload, signing, rollback
│   ├── build_and_test.md           # ESP-IDF build, host unit tests, live 2D verification
│   ├── data_collection.md          # Guided data-collection app: design, curriculum, session data
│   └── training_and_deployment.md  # Data capture, INT8 training, HA deployment
├── main/
│   ├── main.cpp                    # Mode switch (capture vs. inference) & power mgmt init
│   ├── Kconfig.projbuild           # menuconfig: "Magic Wand Hardware" (LEDs, haptic), "Magic Wand Settings (defaults)"
│   ├── data_types.h                # 100 Hz timing, 64x4 GestureWindow, GestureType enum
│   ├── queues.cpp/.h               # Zero-copy ping-pong GestureWindow pool & queues
│   ├── gesture_normalize.cpp/.h    # 64-pt arc-length 2D tip-trajectory normalizer
│   ├── gesture_task.cpp/.h         # BNO085 sampling, settling gate, aiming cone, guided calibration, WoM deep sleep
│   ├── imu_cal_guide.c/.h          # Pure-C pose/rest logic for the guided IMU calibration (host-tested)
│   ├── wand_stats.cpp/.h           # NVS init + persistent boot/wake/spell counters and calibration status
│   ├── wand_settings.cpp/.h        # All portal-editable settings: menuconfig defaults + NVS overrides
│   ├── settings_rules.c/.h         # Pure-C validation of setting values (host-tested)
│   ├── inference_task.cpp/.h       # TFLite Micro [1, 64, 1, 4] INT8 runner + margin filter
│   ├── model.cpp/.h                # Auto-generated INT8 TFLite C++ model array
│   ├── battery_fg.cpp/.h           # OMGS3 MAX17048 fuel gauge, VBUS reader, shared I2C bus
│   ├── battery_guard.cpp/.h        # Low-battery shutdown and the periodic battery check while asleep
│   ├── wifi_mgr.cpp/.h             # Networking API, saved settings, setup portal web page + captive DNS
│   ├── wifi_supervisor.cpp/.h      # Station owner: fast connect, roaming, repair ladder, portal decisions
│   ├── wifi_policy.c/.h            # Pure-C Wi-Fi decisions: reasons, AP ranking, backoff, ladder (host-tested)
│   ├── ha_task.cpp/.h              # Home Assistant MQTT discovery, spells, diagnostics, command buttons
│   ├── ota_update.cpp/.h           # Firmware updates: receive + check an uploaded image, first-boot confirm/rollback
│   ├── ota_image.c/.h              # Pure-C upload checks and /version reply (host-tested)
│   ├── usb_log.cpp/.h              # Logging only while on USB power
│   ├── crash_report.cpp/.h         # Last saved crash (core dump) summarised for Home Assistant
│   ├── crash_summary.c/.h          # Pure-C one-line crash summary (host-tested)
│   ├── wifi_capture_task.cpp/.h    # TCP capture streamer (raw IMU + 64x4 spell, JSON) for training & live verify
│   ├── raw_stream.cpp/.h           # Every IMU reading + detector state, for detector tuning (dev builds)
│   ├── collector_link.cpp/.h       # TLS WebSocket to the data-collection server (dev builds)
│   ├── serial_capture_task.cpp/.h  # Optional UART 64x4 CSV streamer
│   ├── led_status.cpp/.h           # Event-driven RGB status LEDs (LP5813, OMGS3 onboard LED or GPIO PWM backend)
│   ├── haptic.cpp/.h               # Optional vibration motor pulse on accepted spells
│   └── magic_wand.yaml             # Home Assistant dashboard card (event + battery + RSSI)
├── data/
│   └── wifi_capture_gestures.py    # Capture server: plots each cast, saves training captures (JSON)
├── collector/                      # Data-collection server (Docker, behind the reverse proxy): app, admin, wand link
├── training/
│   └── training_script.py          # Subject-split Conv2D trainer & INT8 model.cpp exporter
├── test/
│   ├── CMakeLists.txt                   # Host unit tests (MSVC / gcc / clang) registered with CTest
│   ├── run_host_tests.ps1               # Windows: build + run all host tests with MSVC
│   ├── test_gesture_normalize_host.cpp  # Host C++ invariance & separability test suite
│   ├── test_wifi_policy_host.c          # Host tests for wifi_policy.c
│   ├── test_imu_cal_guide_host.c        # Host tests for imu_cal_guide.c
│   ├── test_settings_rules_host.c       # Host tests for settings_rules.c
│   ├── test_ota_image_host.c            # Host tests for ota_image.c
│   ├── test_crash_summary_host.c        # Host tests for crash_summary.c
│   ├── test_build_config.ps1            # Partition layout, rollback/signing config, key not committed
│   └── test_upload_firmware.ps1         # upload_firmware.ps1 against a mock wand
├── tools/
│   ├── upload_firmware.ps1         # Upload a build to a wand over Wi-Fi and report the outcome
│   └── build_retail.ps1            # Build the retail firmware (sdkconfig.retail) into build-retail/
├── partitions.csv                  # 8 MB flash: NVS + two 3 MB OTA firmware slots + crash dump
├── version.txt                     # Firmware version (shown in Home Assistant and on the settings page)
├── sdkconfig.defaults              # Build settings, grouped and explained: board, updates, boot time, power, Wi-Fi, IMU, LEDs
└── sdkconfig.retail                # Retail build: no logging, same safety checks
```