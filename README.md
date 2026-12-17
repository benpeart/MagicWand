# MagicWand — Orientation-Independent Gesture Control for Home Assistant

Turn everyday home automation into wizardry. **MagicWand** pairs an **ESP32-S3** and **9-DOF BNO085 IMU** with on-device **TensorFlow Lite for Microcontrollers (ESP-NN INT8)** to recognize hand-drawn spells in mid-air and trigger **Home Assistant** automations over Wi-Fi/MQTT—with **no buttons, no grip alignment, and sub-5 ms on-device inference**.

---

## Key Features

* **100% Orientation & Roll Independent:** Pick up the wand at any rotation around the shaft, face any direction in the room, and cast with a wrist flick or full-arm sweep. A mean-aimed, gravity-leveled **64-point, 4-channel 2D tip-trajectory normalizer** (`x_norm, z_norm, dx, dz`) eliminates static/dynamic shaft roll, compass yaw, casting speed, and sweep vigor.
* **Button-Free, False-Trigger Resistant:** Uses BNO085 `ON_TABLE` pickup detection, a 180 ms handheld settling gate, an aiming cone (`-45°` to `+65°`) that a motion must start in and the wand must be held in to arm, a minimum 2D angular arc-length check, and a dedicated `negative` ML class with top-1/top-2 margin rejection.
* **Fast On-Device ML:** A compact `[1, 64, 1, 4]` Depthwise-Separable Conv2D model quantized to full-integer **INT8** runs on the ESP32-S3's ESP-NN SIMD kernels in `< 5 ms` using `< 36 KB` of tensor arena.
* **Repeat-Safe Home Assistant Integration:** Auto-discovers as a native Home Assistant **MQTT `event` entity** (`homeassistant/event/magic_wand_001/spell/config`), so casting the same spell twice in a row triggers automations every time. Automations set a state rather than toggle one, so a repeated cast does no harm.
* **Film-Style Feedback:** A recognized spell plays its own light and vibration effect, running from the hand to the tip; a deliberate cast the wand can't read fizzles; everything else does nothing. The wand is otherwise dark, and a distinct signal says when it couldn't reach Home Assistant ([Spell Detection §9](docs/spell_detection_design.md#9-feedback-what-a-cast-looks-and-feels-like)).
* **Zero-Hardcode Wi-Fi Provisioning & True Wake-on-Motion Sleep:** Picking the wand up opens a password-protected **`MagicWand-Setup-XXXX`** captive portal with live SSID scanning whenever it is unconfigured or can't reach its network; a Wi-Fi supervisor connects in a few hundred ms, roams between access points and repairs its own connection ([Wi-Fi Design](docs/wifi_design.md)); pairs `VBUS`-gated ESP32-S3 Auto Light-Sleep (`WIFI_PS_MAX_MODEM`, `listen_interval = 3`), OMGS3 MAX17048 battery sensing, and true **~0.13 mA BNO085 `STABILITY_DETECTOR` Deep Sleep** (`PS0/WAKE` + `HINTN` EXT0 wake) with a cached known-AP table for fast reconnect.

---

## Spells

Six spells from *A beginner's guide to wand motions*, chosen because the wand can tell them apart from each other and from everyday handling, and because each starts where the wand points when it's ready and goes up or around from there ([why these six](docs/spell_detection_design.md#8-spell-vocabulary)). More can be added once these work well. The list is defined once, in [collector/static/spells.json](collector/static/spells.json), which the firmware, training and tests all check against.

| Class | Spell | Motion | Example Home Assistant Action |
| :---: | :--- | :--- | :--- |
| `0` | `negative` | Pickup, positioning moves, walking, fidgeting, doodles | Ignored (no event fired) |
| `1` | **Expecto Patronum** | Counter-clockwise **circle** | Evening scene |
| `2` | **Avada Kedavra** | **Lightning bolt** drawn upward, with wide zigzags | All lights off |
| `3` | **Arresto Momentum** | Tall **'M'** | Pause media |
| `4` | **Alohomora** | Tall **oval**, clockwise, twice round | Open the blinds (unlocking only behind a condition) |
| `5` | **Petrificus Totalus** | Across to the right, then a long **diagonal** up and back | Stop the vacuum or fans |
| `6` | **Specialis Revelio** | **Spiral** outward, clockwise | Lights on |

---

## Hardware & Architecture Overview

* **MCU:** Unexpected Maker **OMGS3** (`ESP32-S3-PICO-1-N8R2`: 8 MB QIO Flash, 2 MB Quad PSRAM, onboard MAX17048G+T10 I2C fuel gauge on `IO8`/`IO9`)
* **IMU:** Adafruit 9-DOF **BNO085** over **3 MHz SPI** (`DI=IO6, SDA=IO5, SCL=IO4, CS=IO10, PS0/WAKE=IO12, RST=IO13, HINTN=IO14`; `100 Hz` Game Rotation Vector + Linear Accel + Calibrated Gyro, on-change Stability Classifier, and ~0.13 mA `SH2_STABILITY_DETECTOR` wake-on-motion Deep Sleep)
* **Feedback:** RGB LEDs along the shaft (LP5813 on the custom PCB, the OMGS3's own LED on the prototype), a vibration motor (a coin motor on the prototype; an LRA with a TI DRV2605L driver on the custom PCB), and an optional speaker ([Hardware Design §6](docs/hardware_design.md#6-feedback-light-vibration--sound))
* **Firmware:** ESP-IDF v5.5+ / FreeRTOS
  * **Core 1:** BNO08x driver service task ([esp-bno08x-sh2](https://github.com/benpeart/esp-bno08x-sh2), CEVA's SH-2 library over SPI) + `gesture_task` (event-driven IMU segmentation, 64×4 arc-length normalization, zero-copy ping-pong queue, wake-on-motion Deep Sleep) + `inference_task` (TFLite Micro INT8, recognize mode only)
  * **Core 0:** `wifi_mgr` + `wifi_supervisor` (settings, setup portal, connection supervision and roaming), `battery_fg` (OMGS3 MAX17048), `ha_task` (MQTT discovery, diagnostics & events), `wifi_capture_task` (captures to the PC, capture mode only), `collector_link` (the data-collection server, development builds), and event-driven `led_status`

---

## Documentation

| Guide | What It Covers |
| :--- | :--- |
| [**Setup & Configuration**](docs/setup_and_configuration.md) | Development machine setup (ESP-IDF, Python venv), the `MagicWand-Setup-XXXX` Wi-Fi setup portal, the guided BNO085 calibration, and the Home Assistant entities, buttons and diagnostics. |
| [**Build & Test Guide**](docs/build_and_test.md) | Building & flashing the ESP32-S3, running the host-side unit tests and the data-collection server's tests, measuring wake time and battery drain, and live 2D spell verification before recording training data. |
| [**Hardware Design & Power Guide**](docs/hardware_design.md) | OMGS3 pinout, prototype wiring, **complete custom-PCB schematic, netlist & BOM** (BNO086, LP5813 RGB LED driver, DRV2605L haptic driver, optional speaker, USB-C), feedback effects and status lights, low-power mods and wake-on-motion deep sleep. |
| [**Firmware Updates (OTA)**](docs/ota_updates.md) | Updating a sealed wand over Wi-Fi: uploading a build from the settings page or the PC, signing, automatic rollback. |
| [**Wi-Fi Design**](docs/wifi_design.md) | How the wand connects fast, roams between access points and repairs its own connection; when the setup portal opens; recommended router (UniFi) settings; Home Assistant diagnostics. |
| [**Guided Data Collection**](docs/data_collection.md) | The self-service, gamified app that collects training and tuning data from family and friends: what is recorded and why, how casts are judged, the curriculum, and how recordings become training data. Its server runs in Docker on a home server ([collector/README.md](collector/README.md)). |
| [**Spell Detection Design Note**](docs/spell_detection_design.md) | Start/stop detection versus a continuous model, evidence from the first participant sessions, positioning moves, why these six spells, and the film-style feedback. |
| [**Training & Deployment Guide**](docs/training_and_deployment.md) | Capturing training data (spells + `negative` class), training and exporting the INT8 model to `main/model.cpp`, switching to live inference mode, and Home Assistant automations. |
| [**Tools**](tools/README.md) | One page per script in `tools/`: the capture server, detector tuning, spell screening, firmware upload, retail build, collector deploy, boot timing, the wake trace and the power log. |

---

## Quick Start

1. **Configure your machine & wand:** Follow [Setup & Configuration](docs/setup_and_configuration.md) to install ESP-IDF + Python dependencies, flash the wand, pick it up and join its **`MagicWand-Setup-XXXX`** Wi-Fi (`http://192.168.4.1/`) to pick your Wi-Fi network + capture/MQTT server, and follow the guided BNO085 calibration.
2. **Verify normalization live:** Build and flash in capture mode (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`; it sends spells to your PC instead of the recognizer and turns on the status lights, and everything else, including Home Assistant diagnostics, keeps running), then run:
   ```bash
   python tools/capture_server.py --verify-only
   ```
   Wave the wand at different angles and speeds to visually confirm your spells draw cleanly on the 2D plane.
3. **Collect data & train:** Record casts with the [data-collection app](docs/data_collection.md), or ~30–40 reps per spell (and 2–3× `negative` samples) with [the capture server](tools/capture_server.md), then train and export `main/model.cpp`:
   ```bash
   python training/training_script.py --data-dir data/raw
   ```
4. **Deploy to Home Assistant:** Set `#define WAND_CAPTURE_MODE 0` in `main/main.cpp` so spells go to the recognizer, rebuild, flash, and build automations around the auto-discovered `event.magic_wand_spell` entity ([examples](docs/training_and_deployment.md#c3-example-home-assistant-automations)). The **Calibrate IMU** and **Start WiFi setup** buttons and the wand's diagnostics appear on the same device page. After the first USB flash, update the wand over Wi-Fi ([Firmware Updates](docs/ota_updates.md)).

---

## Project Structure

```text
├── docs/
│   ├── setup_and_configuration.md  # Dev machine, Wi-Fi setup portal, IMU calibration, Home Assistant
│   ├── build_and_test.md           # ESP-IDF build, host unit tests, live 2D verification
│   ├── hardware_design.md          # Pinout, wiring, custom-PCB schematic/BOM, feedback, power
│   ├── ota_updates.md              # Firmware updates over Wi-Fi: upload, signing, rollback
│   ├── wifi_design.md              # Wi-Fi supervisor design, router settings, HA diagnostics
│   ├── data_collection.md          # Guided data-collection app: judging, curriculum, session data
│   ├── spell_detection_design.md   # Detector design, positioning moves, spell vocabulary, feedback
│   └── training_and_deployment.md  # Data capture, INT8 training, HA deployment
├── main/
│   ├── main.cpp                    # Mode switch (capture vs. inference) & power mgmt init
│   ├── Kconfig.projbuild           # menuconfig: "Magic Wand Hardware", "Magic Wand Feedback", "Magic Wand Settings (defaults)"
│   ├── data_types.h                # 100 Hz timing, 64x4 GestureWindow, GestureType enum (matches spells.json)
│   ├── queues.cpp/.h               # Zero-copy ping-pong GestureWindow pool & queues
│   ├── gesture_normalize.cpp/.h    # 64-pt arc-length 2D tip-trajectory normalizer
│   ├── gesture_task.cpp/.h         # BNO085 sampling, settling gate, aiming cone, guided calibration, WoM deep sleep
│   ├── imu_cal_guide.c/.h          # Pure-C pose/rest logic for the guided IMU calibration (host-tested)
│   ├── inference_task.cpp/.h       # TFLite Micro [1, 64, 1, 4] INT8 runner + margin filter
│   ├── model.cpp/.h                # Auto-generated INT8 TFLite C++ model array
│   ├── spell_feedback.cpp/.h       # Spell effects, fizzle, "couldn't reach the house"; pauses the detector
│   ├── led_status.cpp/.h           # LED task: effects, status lights (LP5813, OMGS3 onboard LED or GPIO PWM backend)
│   ├── haptic.cpp/.h               # Vibration patterns (strength, duration steps)
│   ├── ha_task.cpp/.h              # Home Assistant MQTT discovery, spells, diagnostics, command buttons
│   ├── wand_stats.cpp/.h           # NVS init + persistent boot/wake/spell counters and calibration status
│   ├── wand_settings.cpp/.h        # All portal-editable settings: menuconfig defaults + NVS overrides
│   ├── settings_rules.c/.h         # Pure-C validation of setting values (host-tested)
│   ├── battery_fg.cpp/.h           # OMGS3 MAX17048 fuel gauge, VBUS reader, shared I2C bus
│   ├── battery_guard.cpp/.h        # Low-battery shutdown and the periodic battery check while asleep
│   ├── battery_state.c/.h          # Pure-C battery state and time to full for Home Assistant (host-tested)
│   ├── power_log.cpp/.h            # Battery charge over time, for the drain in each state (tools/power_log.py)
│   ├── boot_profile.cpp/.h         # How long each step of a boot or wake takes (tools/boot_timing.py)
│   ├── wake_trace.cpp/.h           # IMU readings of the first 5 s after a pickup, in PSRAM (tools/wake_trace.py, dev builds)
│   ├── wifi_mgr.cpp/.h             # Networking API, saved settings, setup portal web page + captive DNS
│   ├── wifi_supervisor.cpp/.h      # Station owner: fast connect, roaming, repair ladder, portal decisions
│   ├── wifi_policy.c/.h            # Pure-C Wi-Fi decisions: reasons, AP ranking, backoff, ladder (host-tested)
│   ├── ota_update.cpp/.h           # Firmware updates: receive + check an uploaded image, first-boot confirm/rollback
│   ├── ota_image.c/.h              # Pure-C upload checks and /version reply (host-tested)
│   ├── usb_log.cpp/.h              # Logging only while on USB power
│   ├── crash_report.cpp/.h         # Last saved crash (core dump) summarised for Home Assistant
│   ├── crash_summary.c/.h          # Pure-C one-line crash summary (host-tested)
│   ├── wifi_capture_task.cpp/.h    # Captures (raw IMU + 64x4 spell, JSON) to the PC capture server, capture mode
│   ├── raw_stream.cpp/.h           # Every IMU reading + detector state, to the collector (dev builds)
│   ├── collector_link.cpp/.h       # TLS WebSocket to the data-collection server (dev builds)
│   └── magic_wand.yaml             # Home Assistant dashboard card (event + battery + RSSI)
├── collector/                      # Data-collection server (Docker, behind the reverse proxy): app, admin, wand link
│   ├── server.py, hub.py, auth.py, store.py  # Routes, wand link and sessions, sign-in, files (collector/README.md)
│   ├── test_collector.py           # Server tests
│   ├── test_app_browser.py         # Participant app in headless Edge, with a simulated wand
│   └── static/                     # Participant app, console, admin page
│       └── spells.json             # The spell list: names, shapes, class order
├── training/
│   ├── spells.py                   # The spell list for Python (reads spells.json)
│   ├── wand_capture.py             # Loads captures; the PC build of the wand's normalizer
│   └── training_script.py          # Subject-split Conv2D trainer & INT8 model.cpp exporter
├── test/
│   ├── CMakeLists.txt                   # Host unit tests (MSVC / gcc / clang) registered with CTest
│   ├── run_host_tests.ps1               # Windows: build + run all host tests with MSVC
│   ├── wand_normalize_lib.cpp           # The normalizer as a PC library, for training and the capture server
│   ├── test_gesture_normalize_host.cpp  # Host C++ invariance & separability test suite
│   ├── test_spell_list_host.cpp         # GestureType matches spells.json
│   ├── test_wifi_policy_host.c          # Host tests for wifi_policy.c
│   ├── test_imu_cal_guide_host.c        # Host tests for imu_cal_guide.c
│   ├── test_settings_rules_host.c       # Host tests for settings_rules.c
│   ├── test_ota_image_host.c            # Host tests for ota_image.c
│   ├── test_crash_summary_host.c        # Host tests for crash_summary.c
│   ├── test_battery_state_host.c        # Host tests for battery_state.c
│   ├── test_detector_rules.py           # Positioning-move rules in tools/detector.py
│   ├── test_build_config.ps1            # Partition layout, rollback/signing config, retail options, key not committed
│   └── test_upload_firmware.ps1         # upload_firmware.ps1 against a mock wand
├── tools/                          # Developer scripts; each has a page of the same name (.md), README.md lists them
│   ├── capture_server.py           # Receives captures on the PC: plots each cast, saves training captures
│   ├── detector.py                 # The wand's spell detector in Python, and session loading
│   ├── tune_detection.py           # Grid-searches the detector settings on recorded sessions
│   ├── spell_vocabulary.py         # Screens spell shapes against each other and recorded handling
│   ├── spell_candidates.json       # More guide shapes for spell_vocabulary.py
│   ├── upload_firmware.ps1         # Upload a build to a wand over Wi-Fi and report the outcome
│   ├── build_retail.ps1            # Build the retail firmware (sdkconfig.retail) into build-retail/
│   ├── deploy_collector.ps1        # Copy the collector to the home server and rebuild it
│   ├── boot_timing.py              # Wake timings over many sleep cycles (MQTT)
│   ├── wake_trace.py               # IMU readings of the first 5 s after a pickup (MQTT)
│   └── power_log.py                # Drain per state from the power log
├── partitions.csv                  # 8 MB flash: NVS + two 3 MB OTA firmware slots + crash dump
├── version.txt                     # Firmware version (shown in Home Assistant and on the settings page)
├── sdkconfig.defaults              # Build settings, grouped and explained: board, updates, boot time, power, Wi-Fi, IMU, LEDs
└── sdkconfig.retail                # Retail build: no logging, same safety checks
```
