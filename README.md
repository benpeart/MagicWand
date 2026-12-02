# MagicWand — Orientation-Independent Gesture Control for Home Assistant

Turn everyday home automation into wizardry. **MagicWand** pairs an **ESP32-S3** and **9-DOF BNO085 IMU** with on-device **TensorFlow Lite for Microcontrollers (ESP-NN INT8)** to recognize hand-drawn spells in mid-air and trigger **Home Assistant** automations over Wi-Fi/MQTT—with **no buttons, no grip alignment, and sub-5 ms on-device inference**.

---

## Key Features

* **100% Orientation & Roll Independent:** Pick up the wand at any rotation around the shaft, face any direction in the room, and cast with a wrist flick or full-arm sweep. A mean-aimed, gravity-leveled **64-point, 4-channel 2D tip-trajectory normalizer** (`x_norm, z_norm, dx, dz`) eliminates static/dynamic shaft roll, compass yaw, casting speed, and sweep vigor.
* **Button-Free, False-Trigger Resistant:** Uses BNO085 `ON_TABLE` pickup detection, a 250 ms handheld settling gate, an aiming-cone pitch filter (`-45°` to `+65°`), a minimum 2D angular arc-length check, and a dedicated `negative` ML class with top-1/top-2 margin rejection.
* **Fast On-Device ML:** A compact `[1, 64, 1, 4]` Depthwise-Separable Conv2D model quantized to full-integer **INT8** runs on the ESP32-S3's ESP-NN SIMD kernels in `< 5 ms` using `< 36 KB` of tensor arena.
* **Repeat-Safe Home Assistant Integration:** Auto-discovers as a native Home Assistant **MQTT `event` entity** (`homeassistant/event/magic_wand_001/spell/config`), so casting the same spell twice in a row (e.g., *Lumos* twice to step brightness) triggers automations every time.
* **Zero-Hardcode Wi-Fi Provisioning & True Wake-on-Motion Sleep:** Automatically opens a **`MagicWand-Setup`** SoftAP captive portal with live SSID scanning and NVS storage whenever unconfigured or unable to connect; pairs `VBUS`-gated ESP32-S3 Auto Light-Sleep (`WIFI_PS_MAX_MODEM`, `listen_interval = 3`), OMGS3 MAX17048 battery sensing, and true **~0.13 mA BNO085 `STABILITY_DETECTOR` Deep Sleep** (`PS0/WAKE` + `HINTN` EXT0 wake) with static IP / RTC-cached fast Wi-Fi reconnect.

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
| `7` | **Wingardium Leviosa** | Smooth **S-wave + upward flick** | Shades Up / Fan / Volume Up |
| `8` | **Expelliarmus** | Crisp **'┐' right-then-down corner** | Lock / Mute / Cancel |
| `9` | *Riddikulus* *(optional)* | Horizontal **flat trough** | Media Play / Skip |
| `10` | *Morsmorde* *(optional)* | Vertical **self-crossing teardrop** | Security / Away Mode |

---

## Hardware & Architecture Overview

* **MCU:** Unexpected Maker **OMGS3** (`ESP32-S3-PICO-1-N8R2`: 8 MB QIO Flash, 2 MB Quad PSRAM, onboard MAX17048G+T10 I2C fuel gauge on `IO8`/`IO9`)
* **IMU:** Adafruit 9-DOF **BNO085** over **3 MHz SPI** (`DI=IO6, SDA=IO5, SCL=IO4, CS=IO10, PS0/WAKE=IO12, RST=IO13, HINTN=IO14`; `100 Hz` Game Rotation Vector + Linear Accel + Calibrated Gyro, on-change Stability Classifier, and ~0.13 mA `SH2_STABILITY_DETECTOR` wake-on-motion Deep Sleep)
* **Firmware:** ESP-IDF v5.5+ / FreeRTOS
  * **Core 1:** BNO08x SPI/SH2 tasks + `gesture_task` (event-driven IMU segmentation, 64×4 arc-length normalization, zero-copy ping-pong queue, wake-on-motion Deep Sleep) + `inference_task` (TFLite Micro INT8)
  * **Core 0:** `wifi_mgr` (NVS + STA + automatic `MagicWand-Setup` SoftAP Web UI + RTC fast-reconnect), `battery_fg` (OMGS3 MAX17048), `ha_task` (MQTT discovery & events) or `wifi_capture_task` (TCP training stream), and event-driven `led_status`

---

## Documentation

| Guide | What It Covers |
| :--- | :--- |
| [**Hardware Design & Power Guide**](docs/hardware_design.md) | OMGS3 pinout & required wiring changes, rigid BNO085 mounting, RF antenna clearance, LED state table & power gating, and true Wake-on-Motion Light/Deep Sleep design. |
| [**Setup & Configuration**](docs/setup_and_configuration.md) | Development machine setup (ESP-IDF, Python venv), automatic `MagicWand-Setup` SoftAP Web UI, and the one-time CEVA/Hillcrest BNO085 calibration procedure. |
| [**Build & Test Guide**](docs/build_and_test.md) | Building & flashing the ESP32-S3, running host-side C++ normalization unit tests, and live 2D spell verification (`--verify-only`) before recording training data. |
| [**Training & Deployment Guide**](docs/training_and_deployment.md) | Collecting training data (spells + `negative` class), training and exporting the INT8 model to `main/model.cpp`, switching to live inference mode, and configuring Home Assistant automations. |

---

## Quick Start

1. **Configure your machine & wand:** Follow [Setup & Configuration](docs/setup_and_configuration.md) to install ESP-IDF + Python dependencies, flash the wand, connect to its **`MagicWand-Setup`** Wi-Fi AP (`http://192.168.4.1/`) to pick your Wi-Fi network + capture/MQTT server, and run the one-time BNO085 calibration.
2. **Verify normalization live:** Build and flash in capture mode (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`), then run:
   ```bash
   python data/wifi_capture_gestures.py --verify-only
   ```
   Wave the wand at different angles and speeds to visually confirm your spells draw cleanly on the 2D plane.
3. **Collect data & train:** Record ~30–40 reps per spell (and 2×–3× `negative` samples) with `data/wifi_capture_gestures.py`, then train and export `main/model.cpp`:
   ```bash
   python training/training_script.py --data-dir data/raw
   ```
4. **Deploy to Home Assistant:** Set `#define WAND_CAPTURE_MODE 0` in `main/main.cpp`, rebuild, flash, and build automations around the auto-discovered `event.magic_wand_spell` entity.

---

## Project Structure

```text
├── docs/
│   ├── hardware_design.md          # OMGS3 pinout, wiring changes, LED states, power management
│   ├── setup_and_configuration.md  # Dev machine, SoftAP Web UI config, BNO085 calibration
│   ├── build_and_test.md           # ESP-IDF build, host unit tests, live 2D verification
│   └── training_and_deployment.md  # Data capture, INT8 training, HA deployment
├── main/
│   ├── main.cpp                    # Mode switch (capture vs. inference) & power mgmt init
│   ├── data_types.h                # 100 Hz timing, 64x4 GestureWindow, GestureType enum
│   ├── queues.cpp/.h               # Zero-copy ping-pong GestureWindow pool & queues
│   ├── gesture_normalize.cpp/.h    # 64-pt arc-length 2D tip-trajectory normalizer
│   ├── gesture_task.cpp/.h         # BNO085 sampling, settling gate, aiming cone, WoM deep sleep
│   ├── inference_task.cpp/.h       # TFLite Micro [1, 64, 1, 4] INT8 runner + margin filter
│   ├── model.cpp/.h                # Auto-generated INT8 TFLite C++ model array
│   ├── battery_fg.cpp/.h           # OMGS3 MAX17048G+T10 I2C fuel gauge + VBUS reader
│   ├── wifi_mgr.cpp/.h             # NVS + STA + automatic SoftAP Web UI + RTC fast-reconnect
│   ├── ha_task.cpp/.h              # Home Assistant MQTT event discovery & MAX17048 telemetry
│   ├── wifi_capture_task.cpp/.h    # TCP 64x4 CSV streamer for training & live 2D verify
│   ├── serial_capture_task.cpp/.h  # Optional UART 64x4 CSV streamer
│   ├── led_status.cpp/.h           # Event-driven LED controller + OMGS3 RGB_PWR power gating
│   └── magic_wand.yaml             # Home Assistant dashboard card (event + battery + RSSI)
├── components/esp32_BNO08x/        # Vendored BNO08x driver with PS0/WAKE & WoM sleep support
├── data/
│   └── wifi_capture_gestures.py    # Real-time 2D spell visualizer & CSV capture server
├── training/
│   └── training_script.py          # Subject-split Conv2D trainer & INT8 model.cpp exporter
├── test/
│   └── test_gesture_normalize_host.cpp  # Host C++ invariance & separability test suite
└── sdkconfig.defaults              # OMGS3 flash/PSRAM, BNO085 SPI+WAKE GPIOs, 160 MHz DFS & PM
```