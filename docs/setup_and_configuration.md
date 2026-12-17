# Setup & Configuration Guide

This guide walks through configuring your development machine, setting up the Magic Wand's network/hardware parameters, and performing the one-time BNO085 IMU calibration.

---

## 1. Development Machine Setup

### A. ESP-IDF Toolchain (Firmware)
1. Install **ESP-IDF v5.5+** (`v5.5.1` verified) using Espressif's official installer for Windows, macOS, or Linux.
2. Open an ESP-IDF terminal (or run `export.bat` / source `export.sh`) and verify the tools are on your `PATH`:
   ```bash
   idf.py --version
   ```
   > **Windows tip:** `export.bat` resolves the ESP-IDF virtual environment using whichever `python.exe` appears first on `PATH` (for example, `idf5.5_py3.12_env` for Python 3.12). If you see a missing virtual environment error, run `install.bat esp32s3` inside your ESP-IDF directory or prepend an existing `C:\Users\<user>\.espressif\python_env\idf5.5_py3.xx_env\Scripts` folder to `PATH`.
3. Verify serial port access:
   * **Windows:** The OMGS3 uses the ESP32-S3's native **USB-Serial/JTAG** interface and enumerates automatically with Windows' built-in USB Serial Device driver (no CP210x driver required).
   * **Linux:** Add your user to the `dialout` group (`sudo usermod -aG dialout $USER`) and log back in.

4. Nothing to install for the BNO085 driver, [esp-bno08x-sh2](https://github.com/benpeart/esp-bno08x-sh2): `main/idf_component.yml` names a tagged release, and the first build downloads it into `managed_components/` (Git must be on your `PATH`). To work on the driver itself, clone it next to this repository and, while you do, replace its `git:` and `version:` lines in `main/idf_component.yml` with `path: ../../esp-bno08x-sh2`.

### B. Host Compiler (Unit Tests)
The host unit tests ([Build & Test §1](build_and_test.md#1-run-the-host-unit-tests)) are built with your PC's own C/C++ compiler. ESP-IDF's compilers only produce ESP32 code, and VS Code's C/C++ extension has no compiler of its own.
* **Windows:** **Build Tools for Visual Studio 2022** with the **Desktop development with C++** workload (or the same workload in Visual Studio 2022). It includes MSVC, CMake and Ninja.
  ```powershell
  winget install Microsoft.VisualStudio.2022.BuildTools --override "--wait --passive --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
  ```
  In VS Code, also install **CMake Tools** (part of the *C/C++ Extension Pack*) to run and debug the tests from the Testing panel.
* **Linux / macOS:** `gcc`/`g++` or `clang`, plus `cmake` (3.16 or newer).

### C. Python Environment (Live 2D Visualizer, Capture & ML Training)
Create a dedicated Python 3.10–3.12 virtual environment from the repository root:

```bash
python -m venv .venv

# Windows (PowerShell)
.\.venv\Scripts\Activate.ps1
# Windows (CMD)
.\.venv\Scripts\activate.bat
# macOS / Linux
source .venv/bin/activate

pip install --upgrade pip
pip install numpy matplotlib tensorflow
```

> **Note:** For `--verify-only` or data capture on a machine without TensorFlow, only `numpy` and `matplotlib` are required. The detector-tuning and spell-screening tools need only `numpy`. Each tool's needs are on its page in [tools/](../tools/README.md).

---

## 2. Wand Firmware Configuration

### A. Wi-Fi Setup Portal (`MagicWand-Setup-XXXX`)
Every Wi-Fi and Home Assistant setting can be changed **on the wand itself**, in a setup web page, with no build environment. The values are kept in the wand's NVS. How the wand decides when to show the portal, and why, is in [Wi-Fi Design](wifi_design.md) §9; the full list of settings and their rules is in §13.

**Defaults (optional, for whoever builds the firmware):** `idf.py menuconfig` → *Magic Wand Settings (defaults)* sets the values a freshly flashed wand starts with, for example your MQTT broker or a portal password other than the public `magicwand`. A wand uses a default until a value is saved in its portal, and goes back to it when the field is cleared there. You can also enter a default Wi-Fi network so new wands join without the portal; don't put passwords in `sdkconfig.defaults` or commit them.

1. **Open the portal by picking the wand up.** It opens immediately when no Wi-Fi network is saved (first flash, NVS erased) or the saved password was rejected, and after about 20–30 s of failed attempts when the saved network can't be found. The LED shows **slow blue breathing** while it is open. There's no timer that re-opens it later: if it closed, pick the wand up again. A connected wand opens it from the Home Assistant **Start WiFi setup** button (§4).
2. Join **`MagicWand-Setup-XXXX`** (the last 4 hex digits of the wand's MAC) with the portal password (`magicwand` unless changed). A captive page should open; if not, browse to **`http://192.168.4.1/`**.
3. The page scans nearby 2.4 GHz networks. Tap your network and enter its password. The other settings are in collapsible sections. A field shows the value saved on this wand, or is empty with the default in grey; clear a field to go back to the default. Passwords are never shown: leave them blank to keep the saved one.
   * **Hostname** (under the Wi-Fi password): the name your router lists the wand under, `magic-wand` by default; give each wand its own. The router learns it from DHCP, so with a static IP it may keep showing an old name.
   * **Home Assistant (MQTT):** device name, device ID (unique per wand; `a-z`, `0-9`, `_`, `-`), broker URI (`mqtt://<broker IP>:1883`; use an IP, `.local` names don't resolve), MQTT username and password.
   * **Setup portal:** the portal's own password (8–63 characters; anyone who joins can change every setting, so change the public default), whether the settings page stays reachable on your home network while the wand is on USB power (**Web access on USB power**, on by default), and how long the portal stays open with nobody connected.
   * **Advanced Wi-Fi:** optional static IP (IP, gateway and netmask together, DNS optional), roaming threshold and hysteresis, DHCP timeout, maximum retry delay, and whether a reboot is allowed as the last repair step. Leave the static IP empty and reserve an address for the wand in your router's DHCP instead: the firmware re-requests its last address on wake, which is almost as fast.
   * **Wand:** whether to prompt for IMU calibration until one succeeds, and the training capture server (the PC running [tools/capture_server.py](../tools/capture_server.md)). Development builds also have the data-collection server URL and wand token ([collector/README.md §3](../collector/README.md#3-point-the-wand-at-the-server)).
   * **Firmware** (below the form): shows the running version and uploads a new `magic_wand.bin`. See [Firmware Updates](ota_updates.md).
4. Tap **Save & Restart**. Every value is checked first; if one is rejected the page says which and nothing is saved. Otherwise the wand saves, forgets the access points it learned on the old network if the network or password changed, and restarts with the new settings. On DHCP it uses the hostname **`magic-wand`**.

**From your home network:** while the wand is on USB power and connected, the same page is at `http://<wand IP>/` (or `http://magic-wand/` if your router resolves host names), with **Web access on USB power** on. The browser asks for a user name and password: any user name, and the portal password. The wand doesn't deep-sleep while this is available; on battery it sleeps as usual and the page is only reachable through the portal.

**While the portal is open** the wand doesn't deep-sleep. It closes after the portal timeout (default 5 minutes) with no phone joined. With a saved network, the wand keeps retrying it every 60 s in the background and closes the portal once it connects.

**Back to factory defaults:** erase only NVS while keeping the firmware:
```bash
python "$IDF_PATH/components/partition_table/parttool.py" --port COMx erase_partition --partition-name=nvs
```
*(Or `idf.py -p COMx erase-flash flash monitor` to wipe everything and reflash.)* This also clears the calibration status and the boot/spell counters, but not the BNO085's own saved calibration. Use it if the portal password is forgotten.

**Network settings for best battery life and roaming** (UniFi example: DTIM 3, BSS Transition, fixed channels 1/6/11, DHCP reservation, firewall rule for MQTT): [Wi-Fi Design](wifi_design.md) §2.

### B. Hardware Pinout Verification (OMGS3)
Verify these defaults in `sdkconfig.defaults` and `main/led_status.cpp` match your OMGS3 wiring:
* **BNO085 SPI + Wake (`sdkconfig.defaults`, `CONFIG_WAND_BNO_PIN_{MOSI,MISO,SCLK,CS,WAKE,RST,HINTN}`; menuconfig → Magic Wand Hardware):**
  * `DI` (MOSI): **GPIO 6** (`MO`)
  * `SDA` (MISO): **GPIO 5** (`MI`)
  * `SCL` (SCLK): **GPIO 4** (`CLK`, 3 MHz)
  * `CS`: **GPIO 10**
  * `PS0/WAKE`: **GPIO 12** *(disconnect BNO085 `PS0` from `3V3` and wire to `IO12`; keep `PS1` tied to `3V3`)*
  * `RST`: **GPIO 13**
  * `HINTN` (`INT`): **GPIO 14** *(`RTC_GPIO14`, active-LOW Deep Sleep wake)*
* **OMGS3 Onboard Peripherals (Automatic — Do Not Reuse):**
  * MAX17048 Fuel Gauge: `IO8` (`SDA`), `IO9` (`SCL`), addr `0x36`, `IO33` (`VBUS`) — handled by `main/battery_fg.cpp`. `IO33` (`VBUS`) also gates Auto Light-Sleep off while plugged into USB-C so flashing/monitoring stays stable.
  * Onboard WS2812B: `IO34` (`RGB_PWR`), `IO35` (`RGB_DATA`) — driven LOW, protected across light sleep via `gpio_sleep_sel_dis()`, and held LOW across deep sleep via `gpio_hold_en()` + `gpio_deep_sleep_hold_en()` in `main/led_status.cpp` / `main/gesture_task.cpp`.
* **IMU Mounting Axis (`main/gesture_normalize.h`):**
  * Default assumes the BNO085/BNO086 `+X` axis points toward the pommel (handle end), so the shaft-tip unit vector is `(-1, 0, 0)`. Update `WAND_SHAFT_AXIS_{X,Y,Z}` if mounted differently.
* **Status LEDs & Haptic (`idf.py menuconfig` → Magic Wand Hardware, `main/Kconfig.projbuild`):**
  * **Custom PCB (default):** `WAND_LED_BACKEND_LP5813`: TI LP5813 on the OMGS3 I2C bus (`IO8`/`IO9`, addr `0x50`), `EN` on `IO1`, 1–4 common-anode RGB LEDs (`WAND_LP5813_LED_COUNT`), boost `WAND_LP5813_BOOST_MV` = 4500, per-color current/white balance `WAND_LP5813_DC_{RED,GREEN,BLUE}`. If the chip doesn't answer, the firmware logs a warning and runs without LEDs.
  * **Prototype:** `WAND_LED_BACKEND_OMGS3_ONBOARD`: the OMGS3's own addressable LED, powered only while lit. `WAND_ONBOARD_LED_BRIGHTNESS` (default 50 %) and `WAND_ONBOARD_LED_ORDER` (GRB; switch to RGB if red or yellow look green). `WAND_LED_BACKEND_NONE`, or the default LP5813 backend (which finds no chip and runs without LEDs), also work. See [Hardware Design §2.3](hardware_design.md#23-prototype-led-feedback--haptic-motor).
  * **`WAND_LED_BACKEND_GPIO_PWM`:** plain LEDs on GPIOs driven by LEDC PWM, pins `WAND_LED_{R,G,B}_GPIO` (default `IO1`/`IO2`/`IO11`). Not used by the current prototype.
  * **Haptic motor:** `WAND_HAPTIC_GPIO` (default `IO7`, `-1` if not fitted) and `WAND_HAPTIC_PULSE_MS` (the calibration tick).
  * **Feedback (`menuconfig` → Magic Wand Feedback):** `WAND_FIZZLE` (on: a cast the wand can't read fizzles) and `WAND_STATUS_LIGHTS` (off: the wand stays dark except for spell effects; capture builds show the status lights anyway). See [Hardware Design §6](hardware_design.md#6-feedback-light-vibration--sound).
  * Wiring and schematic: [Hardware Design & Power Guide](hardware_design.md) §2 (prototype) and §4 (custom PCB).

---

## 3. BNO085 IMU Calibration (Guided)

The BNO085's accelerometer and gyroscope are calibrated once, in the assembled wand, and the result is saved in the BNO085's own flash (CEVA/Hillcrest Doc 1000-4044). Dynamic calibration stays **off** during normal use, so the sensor can't recalibrate itself in the middle of a spell. (It still refreshes the gyro zero-rate bias whenever the wand rests.) Magnetometer calibration isn't needed: the wand uses the Game Rotation Vector, which ignores the magnetometer.

**Starting it:**
* **Automatically:** until a calibration has succeeded once, the wand runs it on the first pickup after every power-on or reset (`WAND_IMU_CAL_PROMPT`, default on). It doesn't run after an ordinary deep-sleep wake.
* **From Home Assistant:** press **Calibrate IMU** on the wand's device page (§4). If the wand is asleep, the press is delivered when it next wakes.

Either way, calibration starts only once the wand is **in your hand and held still**, never while it lies on the table.

**Procedure** (LED: **purple pulse** while collecting poses, **steady purple** once it's time to put the wand down):
1. Hold the wand still in one orientation for about 1 second. A short **green flash and a buzz** confirm the pose. Resting it against something is easier than holding it in the air.
2. Turn the wand to a clearly different orientation (at least 45° away: tip up, tip down, flat, rolled 90°, rolled 180°) and hold it still again. Repeat until **4 poses** are confirmed. On the 4th, a longer flash and buzz mean all poses are done, and the LED stops pulsing and stays **steady purple**. No more pose flashes come after this.
3. **Lay the wand flat on a table** and leave it untouched for about 3 seconds.
4. Result: a green flash and a long buzz mean the calibration was saved. Two red blinks mean it failed, and the previous calibration is kept.

The whole procedure must finish within 2 minutes. Calibration only counts as successful when all poses and the rest were done **and** the sensor reports at least medium accuracy. The sensor's accuracy flag alone isn't trusted, because it can already read "medium" from an earlier calibration.

**Checking the result:** the *IMU calibration* diagnostic in Home Assistant shows `ok`, `timeout` (poses or rest not completed in time), `low_accuracy` (procedure done but accuracy stayed low; repeat it more slowly), `save_failed` or `never`. *IMU accuracy* shows the live rotation-vector accuracy (0–3). The serial log (`idf.py -p COMx monitor`) prints each step.

The pose logic lives in `main/imu_cal_guide.c` and is unit-tested on a PC (`test/test_imu_cal_guide_host.c`).

---

## 4. Home Assistant

The wand uses MQTT discovery, so it appears automatically as a device named **Magic Wand** once the broker settings are saved (§2A). This works in both firmware modes; in capture mode (`WAND_CAPTURE_MODE 1`) spells go to your PC instead of Home Assistant, so the **Spell** event only fires in recognize mode (`WAND_CAPTURE_MODE 0`).

| Entity | Type | Notes |
| :--- | :--- | :--- |
| Spell | Event | Fires for every recognized spell; the `event_type` is the spell's id (`expecto_patronum`, `avada_kedavra`, `arresto_momentum`, `alohomora`, `petrificus_totalus`, `specialis_revelio`), and attributes carry confidence, margin, battery and RSSI. Use it as an automation trigger; examples are in [Training & Deployment §C.3](training_and_deployment.md#c3-example-home-assistant-automations) |
| Battery | Sensor | State of charge (%) |
| Battery state | Sensor | `Charging`, `Full`, `Not charging` (on USB but not filling, e.g. a weak charger or a fault) or `On battery`. Updated within seconds of plugging in or unplugging, and every minute on USB |
| Time to full | Sensor | Estimated minutes until full while charging, from the fuel gauge's charge rate. Empty when not charging and from 98%, where the charger slows down |
| Calibrate IMU | Button | Starts the guided calibration (§3) |
| Start WiFi setup | Button | Opens the setup portal while connected (§2A) |
| ~27 diagnostics | Sensors / binary sensors | Wi-Fi (RSSI, access point, channel, IP, connect time, reconnects, roams, driver restarts, last disconnect reason), power (voltage, USB power, and a charge/drain rate in %/h that is created disabled; enable it in Home Assistant when debugging the battery), system (uptime, boots, wakes, reset reason, last crash, free heap, LED driver), IMU (state: `ok` / `stalled` / `not_found`, accuracy, report timeouts, calibration result) and spell counts. Full list: [Wi-Fi Design](wifi_design.md) §11 |

All values are **retained** on the broker, so Home Assistant shows the last known values while the wand sleeps. Topics are under `wand/<device ID>/` (`spell`, `battery`, `diag`, `status`, `cmd`), plus three for development that Home Assistant ignores: `power` (the power log, [tools/power_log.md](../tools/power_log.md)), `boot_profile` and `wake_trace` (wake timing, [tools/boot_timing.md](../tools/boot_timing.md)). `cmd` takes `calibrate` and `wifi_setup` (what the two buttons send; publishing them yourself, e.g. `mosquitto_pub -t wand/<device ID>/cmd -m calibrate -q 1`, does the same), and in development builds `sleep_test` ([Build & Test](build_and_test.md#measuring-wake-time)). If you change the device ID in the portal, the wand removes the entities it created under the old ID.

The buttons rely on a **persistent MQTT session**: the wand connects with its device ID as a fixed MQTT client ID and `clean_session = false`, so the broker holds a button press for a sleeping wand. Mosquitto (the Home Assistant add-on) does this by default. Two wands with the same device ID would disconnect each other, so give each wand its own in the portal.
