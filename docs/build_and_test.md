# Build & Test Guide

Always validate the math and live 2D normalization **before** spending time recording training data. This guide covers running the host unit tests, building/flashing the ESP32-S3 firmware, and visually verifying spell shapes in real time.

---

## 1. Run the Host Unit Tests

The parts of the firmware that don't touch hardware are compiled with your PC's own compiler and tested in seconds, before anything is flashed. `test/CMakeLists.txt` builds eight C/C++ suites and registers them with CTest, along with a Python check and two PowerShell checks. The C/C++ suites treat compiler warnings as errors (`/W4 /WX` with MSVC, `-Wall -Wextra -Werror` with gcc/clang).

| Suite | Code under test | What it checks |
| :--- | :--- | :--- |
| `gesture_normalize` | `main/gesture_normalize.cpp` | 13 invariants of the 64-point 2D normalizer: static/dynamic 180° shaft roll, yaw/pitch, 350 ms vs 2000 ms tempo, sweep vigor, upward vs downward stroke direction, micro-bump rejection |
| `wifi_policy` | `main/wifi_policy.c` | Disconnect-reason classification, known-AP ranking and benching, backoff/jitter bounds, repair ladder, portal and roam decisions, and when the web server runs and keeps the wand awake (150 checks) |
| `imu_cal_guide` | `main/imu_cal_guide.c` | Guided calibration: pose capture, drift, rest, accuracy and timeout handling (31 checks) |
| `settings_rules` | `main/settings_rules.c` | Every setup-portal field rule: device IDs, passwords, host names, MQTT URIs, IPv4 and static-IP sets, and the web-page password check (110 checks) |
| `ota_image` | `main/ota_image.c` | Firmware uploads: slot size, file type, project name and version read from the image header, and the `/version` reply (35 checks) |
| `spell_list` | `main/data_types.h` | `GestureType` and its names match the class order in `collector/static/spells.json`, the one spell list the app and training use |
| `crash_summary` | `main/crash_summary.c` | The *Last crash* line in Home Assistant: exception names, saved reasons, backtrace trimmed to fit 255 characters with the build ID always kept, and text that can't break the diagnostics JSON (20 checks) |
| `battery_state` | `main/battery_state.c` | The battery state and time to full shown in Home Assistant |
| `detector_rules` | `tools/detector.py` | The positioning-move rules in the Python copy of the detector: a motion that began outside the aiming cone, and a wand held still outside it, don't arm or fire; casts from ready still do (needs Python with `numpy`; skipped without it) |
| `build_config` | `partitions.csv`, `sdkconfig.defaults`, `sdkconfig.retail`, `.gitignore`, `version.txt` | What updates depend on: `nvs` unmoved (settings survive), two equal app slots with room to spare, a coredump partition and crash saving on, rollback and image signing on, the signing key never tracked by git; the retail build never turns off a safety check or turns on the raw IMU stream (needs `pwsh`) |
| `upload_firmware_tool` | `tools/upload_firmware.ps1` | Runs the upload tool against a mock wand: confirmed, rolled back, the same two for a rebuild of the version already running, wrong password, refused image, busy, unreachable (about 1 min; needs `pwsh`) |

### Windows (Visual Studio 2022 Build Tools / MSVC)

Prerequisites: [setup §1B](setup_and_configuration.md#b-host-compiler-unit-tests).

* **One command** (any PowerShell; it sets up the MSVC environment itself):
  ```powershell
  .\test\run_host_tests.ps1
  ```
  It builds into `build-host/`, runs every suite, prints `100% tests passed, 0 tests failed out of 11`, and exits non-zero if anything fails.
* **VS Code:** `Ctrl+Shift+P` → **Tasks: Run Test Task** runs the same script. With the **CMake Tools** extension, `.vscode/settings.json` points it at `test/` (not the ESP-IDF project in the repo root). Select the kit **Visual Studio Build Tools 2022 Release - amd64** once; after that the **Testing** panel lists and runs each suite, and you can set breakpoints in the code under test and debug it with the MSVC debugger.

### Linux / macOS

```bash
cmake -S test -B build-host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

Re-run the tests after changing any of the files in the table, the spell list, `WAND_SHAFT_AXIS_*`, or the thresholds in their headers. To add a suite, add a `wand_host_test(...)` line to `test/CMakeLists.txt`.

### Data-Collection Server Tests

The collector ([collector/README.md](../collector/README.md)) has two test scripts of its own, run with the repository's venv:

```powershell
.\.venv\Scripts\python collector\test_collector.py        # server: sign-in, wand link, sessions, stream lease, low-memory warning (seconds)
.\.venv\Scripts\python collector\test_app_browser.py      # participant app in headless Edge, with a simulated wand (a few minutes)
```

* **`test_collector.py`** (`unittest`, needs `aiohttp`) runs the server in-process with a fake wand and browser.
* **`test_app_browser.py`** (needs `pip install playwright` and Microsoft Edge, or `WAND_TEST_BROWSER=chromium` after `playwright install chromium`) plays a right-handed participant on the keyboard: sign-in, new person, tutorial, wand check, lessons, every kind of question, an undo, and stop and save. It checks the browser logged no errors and that the session files hold the steps, captures and answers. An optional argument sets how many answers to give (default 40). On Windows, set `PYTHONIOENCODING=utf-8` if it fails printing emoji.

Run both after changing anything in `collector/`, before deploying.

---

## 2. Build & Flash the ESP32-S3 Firmware

1. Select the firmware mode in `main/main.cpp`:
   * `#define WAND_CAPTURE_MODE 1` — **Capture**: each spell is sent to the data-collection server or your PC (`wifi_capture_task`) for live 2D verification or training data, and the status lights are on.
   * `#define WAND_CAPTURE_MODE 0` — **Recognize**: each spell goes to the TFLite Micro model (`inference_task`); a recognized spell plays its effect and is sent to Home Assistant, and the wand is otherwise dark.

   The flag only chooses where spells go and whether the status lights show. Everything else runs in both modes: `gesture_task`, `ha_task` (Home Assistant diagnostics and buttons), deep sleep on battery, and firmware updates. So you can test the whole stack before you have trained a model.
2. Set the target (first build or after modifying `sdkconfig.defaults`) and build:
   ```bash
   idf.py set-target esp32s3
   idf.py build
   ```
   > **New source files:** `main/CMakeLists.txt` collects sources with a glob that CMake evaluates only when it configures, so after adding a file under `main/` run `idf.py reconfigure` (otherwise the link fails with undefined references).

   > **Applying `sdkconfig.defaults` changes:** ESP-IDF ignores edits to `sdkconfig.defaults` for options already present in `sdkconfig`. Either delete `sdkconfig` and re-run `idf.py set-target esp32s3` (or `idf.py fullclean` first if CMake reports a target mismatch), or delete just the affected lines from `sdkconfig` and rebuild. The Wi-Fi/lwIP options added for the Wi-Fi supervisor (`ESP_WIFI_SLP_BEACON_LOST_OPT`, `ESP_WIFI_11KV_SUPPORT`, `ESP_WIFI_11R_SUPPORT`, `LWIP_DHCP_RESTORE_LAST_IP`, `LWIP_DHCP_DOES_NOT_CHECK_OFFERED_IP`, `LWIP_IPV6=n`) and the boot-time options (`SPIRAM_MEMTEST=n`, `BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP`, `BOOTLOADER_LOG_LEVEL_WARN`, USB-only `ESP_CONSOLE_*`) need this on an existing checkout. Bootloader options only take effect after a USB flash; a firmware upload over Wi-Fi replaces just the app.
3. Flash and open the serial monitor (the console is the native USB-Serial/JTAG port; any baud rate works):
   ```bash
   idf.py -p COMx flash monitor
   ```
   *(Replace `COMx` with `/dev/ttyACM0` or `/dev/cu.usbmodem*` on Linux/macOS. Press `Ctrl+]` to exit the monitor.)*

   > **Signing key:** builds are signed with `secure_boot_signing_key.pem` in the project root (never committed). Create it once, or restore your backup, before the first build. See [Firmware Updates](ota_updates.md) §2.1.
   >
   > **Over Wi-Fi after the first flash:** USB is needed once to install the two-slot partition table. After that, upload `build/magic_wand.bin` to a wand on USB power from the **Firmware** section of its settings page (`http://<IP>/`), or with [`.\tools\upload_firmware.ps1`](../tools/upload_firmware.md) `-Wand <IP>` (VS Code task **Upload firmware to wand (Wi-Fi)**). See [Firmware Updates](ota_updates.md).

   > **Manual ROM Download Mode recovery:** Normal flashing is hands-free because `VBUS` (`IO33`) pauses Auto Light-Sleep while plugged into USB-C and `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y` is enabled. If a crash or sleep bug ever locks the COM port, hold **BOOT**, tap **RST**, release **BOOT**, run `idf.py -p COMx flash`, and tap **RST** once after flashing to exit the hardware download-mode latch.

### What to Check in Serial Logs on First Boot
Logs appear only while the wand is on USB power: on battery the firmware turns logging off, because nobody can read it and the USB console stalls the CPU when nothing drains it (`main/usb_log.cpp`). Plugging a cable in turns logging back on within a minute.

* `battery_fg: MAX17048 initialized (ver=0x0012, SOC=...%, V=...V, VBUS=1)` — confirms onboard I2C fuel gauge and USB `VBUS` sense.
* `gesture_task: BNO08x quaternion valid` — confirms 3 MHz SPI communication with the BNO085 at 100 Hz.
* `main: ESP-IDF Power Management enabled (DFS 40-160 MHz, light_sleep=0, vbus=1)` — confirms DFS is active while USB `VBUS` safely gates Auto Light-Sleep off (on battery it would read `light_sleep=1, vbus=0`, but logging is off then).
* `wand_stats: boots=... wakes=... cal=... reset=...` — persistent counters and the IMU calibration status loaded from NVS.
* `wifi_sup: Online: <ip> via <bssid> ch <n> (<rssi> dBm) in <ms> ms` — connected; the time is from the start of the attempt to an IP address. With no saved network you'll instead see `Opening setup portal (needed)` and slow blue breathing ([Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)).
* `wifi:pm start, type: 2` (`li: 3`) — confirms `WIFI_PS_MAX_MODEM` with listen interval 3.
* First boot of a never-calibrated wand: `IMU has never been calibrated; calibration starts when the wand is picked up and held still` ([Setup §3](setup_and_configuration.md#3-bno085-imu-calibration-guided)).
* With the status lights on (capture mode, or `WAND_STATUS_LIGHTS`): dim yellow after a pickup, then dim green (**armed**, `IDLE`) after holding the wand still for ~180 ms. In recognize mode the wand stays dark until a spell.

### Retail Build

For finished wands that are handed over, build with `sdkconfig.retail` on top of `sdkconfig.defaults`. It has no logging at all: every log message is compiled out, because nobody reads a handed-over wand's console, so the image is smaller and never spends time formatting text. To diagnose a returned wand, flash the development build over USB. Crash reports still print on a plugged-in console (they don't go through logging), and Home Assistant shows the last reset reason. Everything that keeps a sealed wand safe stays on: stack-overflow checks, watchdogs (a hung task reboots the wand), assertions, rollback and image signing. `test/test_build_config.ps1` fails if `sdkconfig.retail` ever turns one of those off or removes the console. [tools/build_retail.ps1](../tools/build_retail.md) builds it:

```powershell
.\tools\build_retail.ps1        # or VS Code task: Build retail firmware
.\tools\upload_firmware.ps1 -Wand <IP> -Bin build-retail\magic_wand.bin
```

Keep `build-retail\magic_wand.elf` for every retail build you hand over: it is what decodes that build's crash reports (below).

The retail build lives in `build-retail/` with its own `sdkconfig`, regenerated on every build, so it always matches the two defaults files and never touches the development `sdkconfig`. Its silent bootloader only arrives with a USB flash (`idf.py -B build-retail -D SDKCONFIG=build-retail/sdkconfig -p COMx flash`); a Wi-Fi upload replaces just the app, which is fine.

### Crash Reports

Every crash, including a hung task the watchdog catches, is saved to the `coredump` partition before the wand reboots. Home Assistant's **Last crash** diagnostic then shows one line, for example:

```
StoreProhibited in main at 0x4200f3e7; backtrace 0x4200f3e7 0x420dcfd7 0x403809ed; build 356d78f3
```

That is what went wrong, in which task, where, and which build: `build` is the start of the ELF file's SHA-256 (`(Get-FileHash build\magic_wand.elf).Hash`). It stays until the next crash replaces it, and *Last reset reason* says whether the latest restart was a crash (`panic`, `task_watchdog`, ...). To turn the addresses into source lines, either decode them with that build's ELF:

```powershell
xtensa-esp32s3-elf-addr2line -pfC -e build\magic_wand.elf 0x4200f3e7 0x420dcfd7
```

or plug the wand in and read the whole dump (every task's stack and variables):

```powershell
idf.py -p COMx coredump-info      # coredump-debug opens GDB on it
```

A wand whose partition table has no `coredump` partition shows `not saved (needs one USB flash)`: the partition is defined in `partitions.csv`, which only a USB flash installs. To clear a saved crash, erase the partition: `python -m esptool --chip esp32s3 -p COMx erase_region 0x620000 0x20000`.

### Measuring Wake Time

How soon a picked-up wand can take a spell depends on how fast it wakes from deep sleep. The USB log can't show that: the console drops in deep sleep, reconnects about a second after a wake, and printing slows the boot. Instead, every boot of a development build sends one JSON record to `wand/<id>/boot_profile` (retained, no Home Assistant entity) with the time each step was reached, in ms since the chip woke. The record goes out once the wand could arm and MQTT is up; after a pickup, only once it has armed (at most 20 s), so a slow pickup's record still has its `armed` time. The power-log service on the home server keeps every record ([power_log.md](../tools/power_log.md)), since the broker holds only the latest. What these records found, and what was changed, is in [Hardware Design §7, *Wake to armed*](hardware_design.md#tier-2-lying-still-anywhere--wake-on-motion-deep-sleep).

| Field | Meaning |
| --- | --- |
| `cause` | `motion` (picked up), `sleep_test`, `battery_check` (timer wake), `power_on` or `restart` |
| `slept_s`, `wake_to_app` | Time asleep, including any hourly battery checks; ms from the wake to `app_main` (timer wakes only) |
| `imu_init` → `imu_up` | BNO085 start: about 2 ms when it is resumed after a deep sleep, about 170 ms when it has to be reset |
| `first_report`, `quat_valid` | First IMU reading (the gyro needs about 90 ms to power up) |
| `armable` | When the wand could arm if it were in hand: still for 180 ms, as for any spell |
| `wake_cfg` | After a restart only: the BNO085's wake-on-motion (stability detector) configuration record, FRS 0xED85, as 32-bit words; `[]` = never written, so the factory defaults apply |
| `stab_first`, `first_class` | When the BNO085's first stability classification arrived, and what it was. After a pickup, `ON_TABLE` here is the sensor's state from before the sleep, not yet updated |
| `off_table` | When the BNO085 first classed the wand as not on the table (in hand). The wand can't arm before this: until the first classification after a boot it may be lying on the table |
| `aimed` | When it was first in hand and pointing forward (−45° to +65°) |
| `gyro_still`, `accel_still` | When the rotation part and the linear-acceleration part of the motion energy, each on its own, first stayed below the stop level (0.45) for 180 ms. The linear acceleration depends on the BNO085's gravity estimate, which restarts at every wake, so a late `accel_still` with an early `gyro_still` points at that estimate settling rather than the hand moving |
| `armed` | When it actually armed (`null` while it lies on the table): `aimed` → `armed` minus 180 ms is time spent waiting for the hand to hold still |
| `wifi_up`, `mqtt_up` | Network up |

[tools/boot_timing.py](../tools/boot_timing.md) collects these records (no Python packages needed). With `CONFIG_WAND_SLEEP_TEST` (on in `sdkconfig.defaults`, off in retail), it sends the MQTT command `sleep_test <seconds> [quiet] [motion]` to `wand/<id>/cmd`: the wand goes into its normal wake-on-motion deep sleep, even on USB power, and wakes on a timer, so it can be measured many times without anyone touching it.

```powershell
python tools/boot_timing.py --broker <broker IP> --cycles 20            # timer wakes; median and worst case per step
python tools/boot_timing.py --broker <broker IP> --cycles 20 --quiet    # no logging on those boots, as on battery
python tools/boot_timing.py --broker <broker IP> --cycles 10 --motion   # motion can wake it too: counts false (early) wakes
python tools/boot_timing.py --broker <broker IP> --watch 10             # sends nothing: reports the next 10 real pickups
```

* **`--quiet`** times boots the way they run on battery: logging costs about 50 ms per wake.
* **`--motion`** keeps the wake-on-motion sensor armed during the timed sleep. Leave the wand still: any wake before the timer is reported as `WOKE EARLY`, which is a false wake.
* **`--watch N`** is for real use on battery: unplug the wand, let it sleep (15 s on the table), pick it up, and repeat. It shows whether the BNO085 was resumed or had to be reset, and when the wand armed. A motion wake has no timer to say when the chip woke, so the time before `app_main` is taken from `--boot-offset` (default 26 ms, measured on timer wakes).
* **`--csv out.csv`** also writes every cycle to a file.
* **Wake trace:** after a pickup, a development build also sends the IMU readings of its first 5 s to `wand/<id>/wake_trace`, for [tools/wake_trace.py](../tools/boot_timing.md) to show what the sensor reported while the wand armed. The trace takes ≈ 30 KB of PSRAM, only after a pickup, and frees it once sent; retail builds leave it out ([Hardware Design §7](hardware_design.md#7-wi-fi-only-power-management), "Internal RAM", explains why it must stay out of internal RAM).

### Measuring Battery Drain

Battery drain per state (deep sleep, on the table, armed, casting) is worked out from the fuel gauge, without a meter. See [the power log](../tools/power_log.md).

---

## 3. Live 2D Visual Verification (`--verify-only`)

Before recording your dataset, verify that your physical BNO085 mounting axis and normalization produce clean, recognizable 2D spell shapes on your PC.

1. Ensure the wand is flashed with `#define WAND_CAPTURE_MODE 1` and the **Training Capture Server IP** (and port `5000`) is configured in the wand's setup portal (`MagicWand-Setup-XXXX`, [Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)) (`http://192.168.4.1/`).
2. Allow TCP port `5000` through your PC's local firewall—and through your router/VLAN firewall if the wand is on a separate IoT VLAN (e.g., `192.168.2.x` → `192.168.1.x:5000`).
3. Start the [capture server](../tools/capture_server.md) in verification-only mode (no files saved, no prompts):
   ```bash
   python tools/capture_server.py --verify-only
   ```
4. Pick up the wand, hold it still ~180 ms, pointing forward, until the light turns dim green (ready), and cast a few spells. Each cast immediately plots on screen:
   * **Left plot:** 2D caster-facing plane (`x_norm` vs. `z_norm`) colored **green (start) → red (end)** with `(dx, dz)` directional arrows.
   * **Right plot:** The exact `[64 x 4]` normalized channels fed to TFLite.

### Visual Verification Checklist
* **Axis check:** Draw a straight stroke up, then one down, then one to your right. The lines must point up (`+Z`), down (`-Z`) and right (`+X`). Then cast **Arresto Momentum** (a tall M): it must start at the bottom left. If a plot is inverted, mirrored or sideways, check `WAND_SHAFT_AXIS_{X,Y,Z}` in `main/gesture_normalize.h`.
* **Roll invariance check:** Cast **Petrificus Totalus** normally, then rotate the wand $90^\circ$ and $180^\circ$ in your hand and cast it again. All three plots should look nearly identical.
* **Speed & vigor check:** Cast **Expecto Patronum** (CCW circle) once briskly (~400 ms) and once slowly (~1.8 s), then once with a small wrist circle and once with a big arm sweep. All four should produce the same centered unit circle.
* **Pickup-gate check:** Set the wand on the table for a few seconds, then pick it up normally without casting. Nothing should transmit.

The server's plot shows the normalized drawing only. To compare a cast with the spell references and the other spells, use the [data-collection app](data_collection.md), which draws each cast next to its reference.
