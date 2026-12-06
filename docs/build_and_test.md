# Build & Test Guide

Always validate the math and live 2D normalization **before** spending time recording training data. This guide covers running the host unit tests, building/flashing the ESP32-S3 firmware, and visually verifying spell shapes in real time.

---

## 1. Run the Host Unit Tests

The parts of the firmware that don't touch hardware are compiled with your PC's own compiler and tested in seconds, before anything is flashed. `test/CMakeLists.txt` builds five C/C++ suites and registers them with CTest, along with two PowerShell checks. The C/C++ suites treat compiler warnings as errors (`/W4 /WX` with MSVC, `-Wall -Wextra -Werror` with gcc/clang).

| Suite | Code under test | What it checks |
| :--- | :--- | :--- |
| `gesture_normalize` | `main/gesture_normalize.cpp` | 13 invariants of the 64-point 2D normalizer: static/dynamic 180° shaft roll, yaw/pitch, 350 ms vs 2000 ms tempo, sweep vigor, *Lumos* vs *Nox* separability, micro-bump rejection |
| `wifi_policy` | `main/wifi_policy.c` | Disconnect-reason classification, known-AP ranking and benching, backoff/jitter bounds, repair ladder, portal and roam decisions, and when the web server runs and keeps the wand awake (150 checks) |
| `imu_cal_guide` | `main/imu_cal_guide.c` | Guided calibration: pose capture, drift, rest, accuracy and timeout handling (31 checks) |
| `settings_rules` | `main/settings_rules.c` | Every setup-portal field rule: device IDs, passwords, host names, MQTT URIs, IPv4 and static-IP sets, and the web-page password check (110 checks) |
| `ota_image` | `main/ota_image.c` | Firmware uploads: slot size, file type, project name and version read from the image header, and the `/version` reply (35 checks) |
| `build_config` | `partitions.csv`, `sdkconfig.defaults`, `.gitignore`, `version.txt` | What updates depend on: `nvs` unmoved (settings survive), two equal app slots with room to spare, rollback and image signing on, the signing key never tracked by git (needs `pwsh`) |
| `upload_firmware_tool` | `tools/upload_firmware.ps1` | Runs the upload tool against a mock wand: confirmed, rolled back, wrong password, refused image, busy, unreachable (about 30 s; needs `pwsh`) |

### Windows (Visual Studio 2022 Build Tools / MSVC)

Prerequisites: [setup §1B](setup_and_configuration.md#b-host-compiler-unit-tests).

* **One command** (any PowerShell; it sets up the MSVC environment itself):
  ```powershell
  .\test\run_host_tests.ps1
  ```
  It builds into `build-host/`, runs every suite, prints `100% tests passed, 0 tests failed out of 7`, and exits non-zero if anything fails.
* **VS Code:** `Ctrl+Shift+P` → **Tasks: Run Test Task** runs the same script. With the **CMake Tools** extension, `.vscode/settings.json` points it at `test/` (not the ESP-IDF project in the repo root). Select the kit **Visual Studio Build Tools 2022 Release - amd64** once; after that the **Testing** panel lists and runs each suite, and you can set breakpoints in the code under test and debug it with the MSVC debugger.

### Linux / macOS

```bash
cmake -S test -B build-host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

Re-run the tests after changing any of the files in the table, `WAND_SHAFT_AXIS_*`, or the thresholds in their headers. To add a suite, add a `wand_host_test(...)` line to `test/CMakeLists.txt`.

---

## 2. Build & Flash the ESP32-S3 Firmware

1. Select the firmware mode in `main/main.cpp`:
   * `#define WAND_CAPTURE_MODE 1` — **Training / Live 2D Verification Mode** (`gesture_task` + `wifi_capture_task`; deep sleep disabled)
   * `#define WAND_CAPTURE_MODE 0` — **Live Home Assistant Inference Mode** (`gesture_task` + `inference_task` + `ha_task`; deep sleep enabled)
2. Set the target (first build or after modifying `sdkconfig.defaults`) and build:
   ```bash
   idf.py set-target esp32s3
   idf.py build
   ```
   > **New source files:** `main/CMakeLists.txt` collects sources with a glob that CMake evaluates only when it configures, so after adding a file under `main/` run `idf.py reconfigure` (otherwise the link fails with undefined references).

   > **Applying `sdkconfig.defaults` changes:** ESP-IDF ignores edits to `sdkconfig.defaults` for options already present in `sdkconfig`. Either delete `sdkconfig` and re-run `idf.py set-target esp32s3` (or `idf.py fullclean` first if CMake reports a target mismatch), or delete just the affected lines from `sdkconfig` and rebuild. The Wi-Fi/lwIP options added for the Wi-Fi supervisor (`ESP_WIFI_SLP_BEACON_LOST_OPT`, `ESP_WIFI_11KV_SUPPORT`, `ESP_WIFI_11R_SUPPORT`, `LWIP_DHCP_RESTORE_LAST_IP`, `LWIP_DHCP_DOES_NOT_CHECK_OFFERED_IP`, `LWIP_IPV6=n`) need this on an existing checkout.
3. Flash and open the serial monitor (`921600` bps over native USB-Serial/JTAG secondary console):
   ```bash
   idf.py -p COMx flash monitor
   ```
   *(Replace `COMx` with `/dev/ttyACM0` or `/dev/cu.usbmodem*` on Linux/macOS. Press `Ctrl+]` to exit the monitor.)*

   > **Signing key:** builds are signed with `secure_boot_signing_key.pem` in the project root (never committed). Create it once, or restore your backup, before the first build. See [Firmware Updates](ota_updates.md) §2.1.
   >
   > **Over Wi-Fi after the first flash:** USB is needed once to install the two-slot partition table. After that, upload `build/magic_wand.bin` to a wand on USB power from the **Firmware** section of its settings page (`http://<IP>/`), or with `.\tools\upload_firmware.ps1 -Wand <IP>` (VS Code task **Upload firmware to wand (Wi-Fi)**). See [Firmware Updates](ota_updates.md).

   > **Manual ROM Download Mode recovery:** Normal flashing is hands-free because `VBUS` (`IO33`) pauses Auto Light-Sleep while plugged into USB-C and `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y` is enabled. If a crash or sleep bug ever locks the COM port, hold **BOOT**, tap **RST**, release **BOOT**, run `idf.py -p COMx flash`, and tap **RST** once after flashing to exit the hardware download-mode latch.

### What to Check in Serial Logs on First Boot
* `battery_fg: MAX17048 initialized (ver=0x0012, SOC=...%, V=...V, VBUS=1)` — confirms onboard I2C fuel gauge and USB `VBUS` sense.
* `gesture_task: BNO08x quaternion valid` — confirms 3 MHz SPI communication with the BNO085 at 100 Hz.
* `main: ESP-IDF Power Management enabled (DFS 40-160 MHz, light_sleep=0, vbus=1)` — confirms DFS is active while USB `VBUS` safely gates Auto Light-Sleep off (switches to `light_sleep=1, vbus=0` on battery).
* `wand_stats: boots=... wakes=... cal=... reset=...` — persistent counters and the IMU calibration status loaded from NVS.
* `wifi_sup: Online: <ip> via <bssid> ch <n> (<rssi> dBm) in <ms> ms` — connected; the time is from the start of the attempt to an IP address. With no saved network you'll instead see `Opening setup portal (needed)` and slow blue breathing ([Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)).
* `wifi:pm start, type: 2` (`li: 3`) — confirms `WIFI_PS_MAX_MODEM` with listen interval 3.
* First boot of a never-calibrated wand: `IMU has never been calibrated; calibration starts when the wand is picked up and held still` ([Setup §3](setup_and_configuration.md#3-bno085-imu-calibration-guided)).
* LED transitions from **Waking** fade-in to dim steady **Armed (`IDLE`)** after holding the wand still for ~250 ms.

---

## 3. Live 2D Visual Verification (`--verify-only`)

Before recording your dataset, verify that your physical BNO085 mounting axis and normalization produce clean, recognizable 2D spell shapes on your PC.

1. Ensure the wand is flashed with `#define WAND_CAPTURE_MODE 1` and the **Training Capture Server IP** (and port `5000`) is configured in the wand's setup portal (`MagicWand-Setup-XXXX`, [Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)) (`http://192.168.4.1/`).
2. Allow TCP port `5000` through your PC's local firewall—and through your router/VLAN firewall if the wand is on a separate IoT VLAN (e.g., `192.168.2.x` → `192.168.1.x:5000`).
3. Start the real-time visualizer in verification-only mode (no files saved, no prompts):
   ```bash
   python data/wifi_capture_gestures.py --verify-only
   ```
4. Pick up the wand, pause ~250 ms until the LED glows steady (armed), and cast a few spells. Each cast immediately plots on screen:
   * **Left plot:** 2D caster-facing plane (`x_norm` vs. `z_norm`) colored **green (start) → red (end)** with `(dx, dz)` directional arrows.
   * **Right plot:** The exact `[64 x 4]` normalized channels fed to TFLite.

### Visual Verification Checklist
* **Axis check:** Cast **Lumos** (straight up) and **Nox** (straight down). The line must point straight up (`+Z`) for *Lumos* and straight down (`-Z`) for *Nox*. If it is inverted or sideways, check `WAND_SHAFT_AXIS_{X,Y,Z}` in `main/gesture_normalize.h`.
* **Roll invariance check:** Cast **Expelliarmus** (`┐`) normally, then rotate the wand $90^\circ$ and $180^\circ$ in your hand and cast it again. All three plots should look nearly identical.
* **Speed & vigor check:** Cast **Expecto Patronum** (CCW circle) once briskly (~400 ms) and once slowly (~1.8 s), then once with a small wrist circle and once with a big arm sweep. All four should produce the same centered unit circle.
* **Pickup-gate check:** Set the wand on the table for a few seconds, then pick it up normally without casting. Nothing should transmit.
