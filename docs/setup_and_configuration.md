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

### B. Host C++ Compiler (Unit Tests)
To run the fast host-side normalization unit tests (`test/test_gesture_normalize_host.cpp`), install any C++17 compiler:
* **Linux / macOS:** `g++` or `clang++`
* **Windows:** MinGW-w64 (`g++` via MSYS2) or WSL2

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

> **Note:** For `--verify-only` or data capture on a machine without TensorFlow, only `numpy` and `matplotlib` are required.

---

## 2. Wand Firmware Configuration

### A. Automatic SoftAP Wi-Fi Setup Portal (`MagicWand-Setup`)
No hardcoded Wi-Fi SSID or password files are required. All network and server settings are stored persistently in NVS (`wand_cfg` namespace):

1. Flash and boot the wand. If no Wi-Fi credentials are stored in NVS—or if the wand cannot connect to its saved network after 5 retries on boot—it automatically starts an open SoftAP named **`MagicWand-Setup`** (LED enters slow blue breathing).
2. Connect a phone or laptop to **`MagicWand-Setup`**. A captive portal should open automatically; if not, navigate to **`http://192.168.4.1/`**.
3. The Web UI automatically scans nearby 2.4 GHz networks (`Scan Wi-Fi Networks`). Tap an SSID to populate it, enter the password, and optionally expand **Home Assistant MQTT, Capture Server & Static IP** to adjust the pre-filled defaults:
   * **MQTT Broker URI:** Static IPv4 of your Home Assistant / Mosquitto broker (default `mqtt://192.168.2.145:1883`).
   * **MQTT Username / Password:** Optional Home Assistant MQTT credentials.
   * **Training Capture Server IP & Port:** IPv4 and port of the machine running `data/wifi_capture_gestures.py` (default `192.168.1.198`, port `5000`).
   * **Static IPv4 / Gateway / Netmask:** Optional (defaults `192.168.2.71` / `192.168.2.1` / `255.255.255.0`). Setting all three eliminates the 500–1500 ms DHCP handshake after Deep Sleep wake for sub-500 ms reconnect. Ensure the gateway sits inside the same subnet as the static IP.
4. Click **Save & Connect**. Settings are saved to NVS, stale RTC BSSID cache is cleared, and the wand reboots onto your Wi-Fi network.
   * On DHCP networks, the wand advertises the hostname **`magic-wand`** (`CONFIG_LWIP_LOCAL_HOSTNAME="magic-wand"` in `sdkconfig.defaults`). Static IP skips DHCP Option 12, so set a friendly client alias on your router if desired.

> **Re-entering setup mode:** Once the wand has connected successfully during a session, a transient router reboot uses capped exponential backoff instead of dropping into SoftAP mode. To re-open `MagicWand-Setup`, either boot out of range of the saved AP (falls back after 5 failed attempts) or wipe only NVS while keeping your firmware intact:
> ```bash
> python "$IDF_PATH/components/partition_table/parttool.py" --port COMx erase_partition --partition-name=nvs
> ```
> *(Or run `idf.py -p COMx erase-flash build flash monitor` to wipe and reflash in one step.)*

### B. Hardware Pinout Verification (OMGS3)
Verify these defaults in `sdkconfig.defaults` and `main/led_status.cpp` match your OMGS3 wiring:
* **BNO085 SPI + Wake (`sdkconfig.defaults`):**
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
  * Default assumes BNO085 silkscreen `+X` points toward the handle, so the shaft-tip unit vector is `(-1, 0, 0)`. Update `WAND_SHAFT_AXIS_{X,Y,Z}` if mounted differently.
* **External Tip LED Feedback (`main/led_status.cpp` / `main/CMakeLists.txt`):**
  * Configure `WAND_LED_{R,G,B}_GPIO` on spare pins (`IO1`, `IO2`, `IO7`) and optional `WAND_LED_PWR_GPIO` (`IO11`) when wired (see [Hardware Design & Power Guide](hardware_design.md)).

---

## 3. One-Time BNO085 Calibration (CEVA / Hillcrest Procedure)

Per CEVA/Hillcrest Doc 1000-4044, dynamic calibration is **disabled during normal runtime** so mid-spell recalibration steps never corrupt gestures. (Even with dynamic calibration disabled, the BNO085 still updates stationary gyro zero-rate bias automatically when resting.) Perform this one-time calibration after assembling the wand:

1. Trigger calibration by calling `gesture_task_request_calibration()` (for example, from your calibration build/command) and watch the serial monitor (`idf.py -p COMx monitor`).
2. When the LED enters the **Calibrating** magenta pulse (and serial logs prompt you):
   * Hold the assembled wand steady in **4–6 distinct orientations** (~1 second each—tip up, tip down, flat, rolled 90°, rolled 180°) until Game Rotation Vector, Linear Accelerometer, and Calibrated Gyroscope accuracy reach **Medium (`2`)** or **High (`3`)**.
   * Set the wand completely stationary on a flat table for **2.5–3 seconds** to lock the gyroscope zero-rate bias.
3. The firmware calls `imu.dynamic_calibration_save()` to write the Dynamic Calibration Data (DCD) into the BNO085's internal flash, then calls `imu.dynamic_calibration_autosave_disable()` and `imu.dynamic_calibration_disable(BNO08xCalSel::all)` for normal runtime.
4. *(Optional)* Magnetometer calibration is **not** needed—the wand uses **Game Rotation Vector**, which fuses only accelerometer + gyroscope and is immune to household magnetic interference.
