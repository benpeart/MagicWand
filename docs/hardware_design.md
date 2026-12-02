# Magic Wand — Hardware, LED & Power Management Design Guide

## 1. System Hardware Summary

| Subsystem | Component | Notes |
| :--- | :--- | :--- |
| **MCU** | Unexpected Maker OMGS3 (`ESP32-S3-PICO-1-N8R2`) | 8 MB QIO Flash, 2 MB Quad PSRAM, 160 MHz DFS, onboard MAX17048G+T10 I2C LiPo fuel gauge (`IO8`/`IO9`), LP4055A USB-C charger, switchable onboard WS2812B (`IO34`/`IO35`) |
| **IMU** | Adafruit 9-DOF BNO085 | SPI mode at **3 MHz SCLK**, `PS0/WAKE` wired to `GPIO 12`, `HINTN` wired to `GPIO 14` (`RTC_GPIO14`) for active-LOW Deep Sleep wake |
| **Battery** | 1S LiPo (3.7 V, 350–600 mAh cylindrical or slim pouch) | Fits inside the lower handle; JST-PH / solder pads to OMGS3 `VBAT` / `GND`, monitored by onboard MAX17048 (`0x36`) |
| **Wireless** | Wi-Fi 2.4 GHz + SoftAP Captive Portal (`MagicWand-Setup`) | Zero hardcoded SSIDs; Home Assistant MQTT `event` entity + `WIFI_PS_MAX_MODEM` + fast static IP / RTC-cached wake reconnect |
| **User Feedback** | Common-Cathode RGB LED **or** 1× WS2812B/SK6812 | Onboard OMGS3 WS2812B (`IO34`/`IO35`) is driven and held LOW by default to save ~1 mA; see Section 3 for external tip LED wiring |
| **Optional Haptic** | 1× 3 V micro coin vibration motor | Driven via N-MOSFET + flyback diode for a 40 ms pulse on accepted spell |

### Verified OMGS3 ↔ BNO085 SPI + Wake Pinout (`sdkconfig.defaults`)

All BNO085 pins use OMGS3's native silkscreen SPI pins (`IO4`/`IO5`/`IO6`) plus non-conflicting RTC GPIOs (`IO10`/`IO12`/`IO13`/`IO14`), avoiding the onboard MAX17048 I2C bus (`IO8`/`IO9`/`IO21`), strapping pins (`IO0`/`IO3`), and onboard RGB LED (`IO34`/`IO35`):

| BNO085 Pin | OMGS3 GPIO | OMGS3 Silkscreen | RTC Capable | Notes |
| :--- | :---: | :---: | :---: | :--- |
| `DI` (MOSI) | **GPIO 6** | `MO` (`IO6`) | `RTC_GPIO6` | SPI MOSI |
| `SDA` (MISO) | **GPIO 5** | `MI` (`IO5`) | `RTC_GPIO5` | SPI MISO |
| `SCL` (SCLK) | **GPIO 4** | `CLK` (`IO4`) | `RTC_GPIO4` | SPI SCLK (`3 MHz`) |
| `CS` | **GPIO 10** | `IO10` | `RTC_GPIO10` | SPI Chip Select (held HIGH in deep sleep) |
| `PS0/WAKE` | **GPIO 12** | `IO12` | `RTC_GPIO12` | Active-LOW SPI wake (HIGH across reset to select SPI mode; held HIGH in deep sleep) |
| `RST` | **GPIO 13** | `IO13` | `RTC_GPIO13` | Active-LOW hardware reset (held HIGH in deep sleep) |
| `INT` (`HINTN`) | **GPIO 14** | `IO14` | `RTC_GPIO14` | Active-LOW host interrupt & ESP32-S3 `EXT0` Deep Sleep wake |
| `PS1` | `3V3` | `3V3` | — | Tied HIGH permanently (together with `PS0=HIGH` at reset selects SPI mode) |
| `VIN` / `GND` | `3V3` / `GND` | `3V3` / `GND` | — | Powered from OMGS3 3.3 V rail |

### OMGS3 Onboard Reserved Pins (Do Not Reuse for BNO085)

| OMGS3 GPIO | Onboard Function | Firmware Handling |
| :---: | :--- | :--- |
| `IO8` / `IO9` | MAX17048G+T10 I2C `SDA` / `SCL` (10 kΩ pull-ups `R5`/`R6` on PCB) | Used by `main/battery_fg.cpp` (`0x36`, reg `0x04` SOC / `0x02` VCELL) |
| `IO21` | MAX17048 `~FG_ALERT` interrupt | Reserved (not broken out on edge header) |
| `IO33` | `VBUS` 5 V USB presence detect | Read by `battery_fg_is_vbus_present()` to gate Auto Light-Sleep off during USB-C flashing/monitoring and suppress low-battery blink while charging |
| `IO34` / `IO35` | Onboard WS2812B1515 `RGB_PWR` / `RGB_DATA` | Driven LOW, exempted from light-sleep isolation (`gpio_sleep_sel_dis()`), and held LOW across deep sleep (`gpio_hold_en()` + `gpio_deep_sleep_hold_en()`) to eliminate ~1 mA quiescent current |
| `IO43` / `IO44` | `UART0 TX` / `RX` | Primary serial console (`921600` bps), mirrored to native USB-Serial/JTAG secondary console |
| `IO0` / `IO3` | ESP32-S3 strapping pins | Avoid for SPI CS/active outputs |
| `IO1`, `IO2`, `IO7`, `IO11` | **Free edge GPIOs** | Available for external tip RGB LED (`WAND_LED_{R,G,B}_GPIO`) or haptic motor |

### Required Hardware Wiring Changes (from Previous Prototype)

Because the hardware is not permanently soldered yet, apply these wiring changes to stabilize SPI, enable the MAX17048 fuel gauge, and achieve true low-power Wake-on-Motion Deep Sleep:

1. **Free OMGS3 `IO8` and `IO9` for the onboard MAX17048 I2C fuel gauge:**
   * Previously, BNO085 SPI `SDA` (MISO) and `SCL` (SCLK) were mapped to `IO8`/`IO9`, which are hardwired on the OMGS3 PCB to the MAX17048 with 10 kΩ pull-ups (`R5`/`R6`).
   * **Rewire** BNO085 SPI to OMGS3's native SPI pins: `SCL → IO4`, `SDA → IO5`, `DI → IO6`, and `CS → IO10`.
2. **Disconnect BNO085 `PS0` from `3V3` and wire `PS0/WAKE` to OMGS3 `IO12`:**
   * Leave **`PS1` tied to `3V3`** (or solder the `PS1` jumper on the Adafruit BNO085 breakout), and make sure **`PS0` is NOT bridged to `3V3`**—wire `PS0` directly to **OMGS3 `IO12`**.
   * Why: Per BNO085 datasheet §1.2.4.3 & §6.5.4, the host **must** pulse `PS0/WAKE` LOW to wake the BNO085 for an SPI write whenever no periodic sensor reports are running (such as during or after `sh2_devSleep()`). The driver holds `IO12` HIGH across reset to guarantee SPI mode selection, pulses it LOW for 200 µs whenever an SPI write occurs while `HINTN` is idle HIGH, and latches it HIGH with `gpio_hold_en()` during ESP32-S3 deep sleep.
3. **Keep BNO085 `RST` on `IO13` and `INT` (`HINTN`) on `IO14`:**
   * Both are RTC GPIOs, allowing `gpio_hold_en()` on `CS`/`RST`/`WAKE` and active-LOW `EXT0` wake on `IO14` (`RTC_GPIO14`).
4. **Decoupling & Short SPI Leads:**
   * Keep the 6 SPI+control wires between the OMGS3 and BNO085 as short as practical (< 8–10 cm) for clean 3 MHz SPI signaling, and ensure a solid `GND` connection between the boards.
5. **External Tip LED Power Hygiene (when wired):**
   * Prefer a plain common-cathode RGB LED on free pins (`IO1`, `IO2`, `IO7`) with 150–330 Ω series resistors (`0 µA` off). If using an addressable tip WS2812B instead, gate its `VDD` with a high-side P-MOSFET controlled by `IO11` (`WAND_LED_PWR_GPIO`). The OMGS3's onboard WS2812B (`IO34`/`IO35`) is already driven and held LOW by firmware.

---

## 2. Physical Wand Construction & Mechanical Tips

1. **Mount the BNO085 rigidly near the upper handle / balance point:**
   * Avoid mounting the IMU out near a flexible wand tip (whip flex injects ringing) or loose inside a hollow tube. Press-fit, epoxy, or bolt the breakout to an internal 3D-printed sled so the board cannot shift relative to the shaft.
   * Align the silkscreen `+X` arrow directly toward the handle bottom (`WAND_SHAFT_AXIS = (-1, 0, 0)`). Keep mechanical skew under $2^\circ\text{--}3^\circ$; if remounted at an angle, update `WAND_SHAFT_AXIS_*` in `main/gesture_normalize.h`.
2. **Enforce consistent hand placement ergonomically:**
   * Shape a clear handle bolster or pommel at the base so users naturally grip the same region without thinking. Static and dynamic shaft roll are completely canceled by the 2D tip normalizer, so people can twist the wand freely in their hand.
3. **RF & Antenna Clearance:**
   * Keep at least 10 mm of non-conductive wood/PLA/resin clearance around the ESP32-S3 antenna end of the OMGS3. Do not wrap the antenna area in conductive paint, foil, or metal trim.
   * Place the LiPo cell in the lower handle, the OMGS3 in the upper handle (antenna oriented toward the shaft), and the BNO085 slightly ahead of the antenna.
4. **Light Pipe / Tip Diffuser:**
   * Run thin 30 AWG silicone wires down a hollow channel to a frosted acrylic/PETG tip diffuser—or mount the LED at the base of a 2–3 mm acrylic/fiber-optic light pipe running to the tip so no fragile wires traverse the narrow tip.
5. **Serviceability & USB-C Access:**
   * Design a threaded or bayonet pommel cap exposing the OMGS3 USB-C port for charging, serial logs, and one-time BNO085 calibration without disassembling the wand.

---

## 3. LED Feedback Specification (`main/led_status.h/.cpp`)

| Wand State | LED Pattern | User Meaning |
| :--- | :--- | :--- |
| **Deep Sleep (`ON_TABLE`)** | Off (`0 µA`) | Sleeping on table |
| **Waking / `SETTLING`** | Soft brief warm fade-in | Felt pickup; hold steady ~250 ms |
| **Armed & Ready (`IDLE`)** | Dim steady warm-white (~8% duty) | Ready to cast a spell |
| **Casting (`ACTIVE`)** | Brightening cyan-white pulse | Actively recording spell motion |
| **Spell Accepted & Sent** | Crisp bright cyan-white flash (500 ms) | Home Assistant event dispatched |
| **Rejected / Unknown** | Two quick dim amber blinks | Spell unrecognized; try again |
| **Wi-Fi Provisioning AP** | Slow blue breathing | SoftAP captive portal active |
| **BNO085 Calibration** | Magenta pulse | One-time accel + gyro DCD calibration |
| **Low Battery ($\le 15\%$)** | Brief red double-flash on wake | Time to recharge |

### Hardware LED Choice & Zero-Leakage Power Hygiene
* **Recommended (Simplest, `0 µA` off):** Common-cathode **plain RGB LED** (5 mm diffused or 5050 SMD) driven from 3 ESP32-S3 LEDC PWM GPIOs through 150–330 $\Omega$ series resistors. Draws `0 µA` when off and requires no power-gating FET.
* **Alternative (Addressable WS2812B / SK6812):** Addressable LEDs draw **0.5–1.0 mA quiescent current even at `RGB(0,0,0)`**. Power them from a P-MOSFET high-side switch controlled by `WAND_LED_PWR_GPIO`.
* **Light-Sleep & Deep-Sleep Pin Handling:** `led_status_protect_from_light_sleep()` exempts `IO34`/`IO35` and any wired external tip LED pins from automatic light-sleep pad isolation (`gpio_sleep_sel_dis()`), preventing flicker during `WAND_LED_ARMED`. Before Deep Sleep, `led_status_power_off()` drives every LED pin to its leak-free OFF level (respecting `WAND_LED_ACTIVE_LOW`, or driving `0` if `WAND_LED_PWR_GPIO` cuts `VDD` to prevent ESD backfeed), cuts `WAND_LED_PWR_GPIO` and `IO34`, and enables `gpio_hold_en()` (latched across deep sleep by `gpio_deep_sleep_hold_en()`).

---

## 4. Wi-Fi-Only Power Management (Hardware + Software)

### Tier 1: Awake & In-Hand (Active / Idle Between Casts)
* **IMU at 100 Hz (Event-Driven):** Runs `rv_game`, `linear_accelerometer`, and `cal_gyro` at **100 Hz** plus `stability_classifier` in **on-change mode (max 5 Hz)** (~300–305 reports/sec total) over **3 MHz SPI** pinned to Core 1, with `gesture_task` blocking cleanly on `imu.data_available()`.
* **ESP-IDF Dynamic Frequency Scaling + `VBUS`-Gated Auto Light-Sleep:**
  * `sdkconfig.defaults` enables `CONFIG_PM_ENABLE=y`, `CONFIG_PM_DFS_INIT_AUTO=y`, `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y`, `CONFIG_ESP_WIFI_SLP_IRAM_OPT=y`, and `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y`.
  * `main/main.cpp` initializes all peripherals first, exempts active BNO085 (`IO4/5/6/10/12/13/14`), MAX17048 (`IO8/9`), and LED (`IO34/35` + tip LED) pins from `CONFIG_PM_SLP_DISABLE_GPIO` via `gpio_sleep_sel_dis()` (keeping unused pins isolated to save ~200–300 µA), and then calls `esp_pm_configure()` with `max_freq_mhz = 160`, `min_freq_mhz = 40`, and `light_sleep_enable = !battery_fg_is_vbus_present()` (Auto Light-Sleep enabled on battery, paused while plugged into USB-C so native USB-Serial/JTAG stays rock-solid).
  * `main/wifi_mgr.cpp` sets **`WIFI_PS_MAX_MODEM`** with `listen_interval = 3` (~307 ms wake interval regardless of AP DTIM period), keeping idle associated Wi-Fi current near ~1 mA without requiring router DTIM changes.
  * `main/led_status.cpp` sleeps event-driven (`portMAX_DELAY`) during static states (`OFF`, `ARMED`, `SPELL_OK`) instead of waking Core 0 at 33 Hz.
* **Telemetry Throttling:** Battery (from onboard MAX17048) + RSSI publish only on wake, piggybacked on spell casts, and at most once every 5 minutes while continuously awake. MQTT `keepalive` is set to `120 s`.

### Tier 2: On Table → Hardware Wake-on-Motion Deep Sleep (~140 µA Total System)
1. **Trigger:** After 45 seconds of continuous `BNO08xStability::ON_TABLE` (`main/gesture_task.cpp`, inference mode only), firmware flushes any queued spell and QoS-1 final battery telemetry on Core 0, caches the AP's BSSID and Wi-Fi channel into `RTC_DATA_ATTR` memory, stops Wi-Fi, cuts and holds LED power rails LOW (`IO34`/`IO35`), and invokes `imu.enter_wake_on_motion_sleep(BNO08xWakeSource::STABILITY_DETECTOR)`.
2. **Ultra-Low-Power BNO085 Wake Source (~0.13 mA):**
   * `enter_wake_on_motion_sleep()` disables all active 100 Hz reports (safe with `PS0/WAKE` on `IO12`), enables accel-only `SH2_STABILITY_DETECTOR` (`0x1C`, `wakeupEnabled = true`, `alwaysOnEnabled = true`, **0.13 mA** total per datasheet Table 6-14—vs. 10.35 mA for gyro-based `stability_classifier`), puts the hub into SH-2 Sleep (`sh2_devSleep()`), drains residual SHTP responses until `HINTN` stays continuously HIGH for 50 ms, and disables the `HINTN` ISR.
   * Firmware latches `CS` (`IO10`), `RST` (`IO13`), and `PS0/WAKE` (`IO12`) HIGH via `gpio_hold_en()`, calls `gpio_deep_sleep_hold_en()` so non-RTC digital pins (`IO34`/`IO35`, tip LEDs) also stay latched, arms `esp_sleep_enable_ext0_wakeup(GPIO_NUM_14, 0)`, configures RTC pull-up on `HINTN` (`IO14`), and enters `esp_deep_sleep_start()`.
   * On pickup, the BNO085 detects `STABILITY_EXITED`, pulls `HINTN` LOW, and wakes the ESP32-S3; on boot `app_main()` calls `gpio_deep_sleep_hold_dis()` and `release_bno_deep_sleep_holds()` releases all pin holds before peripheral init.
3. **Sub-500 ms Fast Wake & Parallel Reconnect:**
   * Configure an optional static IPv4 (`Static IP / Gateway / Netmask`, defaults `192.168.2.71` / `192.168.2.1` / `255.255.255.0`) in the `MagicWand-Setup` Web UI to skip the 500–1500 ms DHCP handshake.
   * Use a static IPv4 MQTT broker URI (default `mqtt://192.168.2.145:1883`) to avoid mDNS lookup latency.
   * `wifi_mgr` performs `WIFI_FAST_SCAN` directly on the RTC-cached BSSID/channel on Core 0 *in parallel* while the user lifts the wand, pauses 250 ms (`SETTLING`), and casts their ~1 s spell on Core 1—hiding reconnect latency completely.
4. **Battery Fuel Gauge (OMGS3 MAX17048G+T10):**
   * `main/battery_fg.cpp` reads MAX17048 SOC (`0x04`, Q8.8 %) and cell voltage (`0x02`, 78.125 µV/LSB) over I2C (`IO8=SDA`, `IO9=SCL`, addr `0x36`), and checks `IO33` (`VBUS`) to gate Auto Light-Sleep and suppress low-battery blinks while charging over USB-C.

---

## 5. BNO085 Calibration Architecture (CEVA / Hillcrest Doc 1000-4044)

Dynamic calibration is intentionally **disabled during normal runtime** (`imu.dynamic_calibration_disable(BNO08xCalSel::all)` and `imu.dynamic_calibration_autosave_disable()`) so mid-spell step corrections never distort gestures. Stationary gyroscope zero-rate bias still updates automatically whenever the wand rests, and Game Rotation Vector ignores the magnetometer so household magnetic interference has no effect.

Follow the step-by-step one-time assembly calibration procedure in [Setup & Configuration §3](setup_and_configuration.md#3-one-time-bno085-calibration-ceva--hillcrest-procedure).
