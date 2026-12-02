# Build & Test Guide

Always validate the math and live 2D normalization **before** spending time recording training data. This guide covers running the host unit tests, building/flashing the ESP32-S3 firmware, and visually verifying spell shapes in real time.

---

## 1. Run Host-Side Normalization Unit Tests

The host test suite (`test/test_gesture_normalize_host.cpp`) compiles `main/gesture_normalize.cpp` natively on your PC and verifies 13 invariants—including static/dynamic $180^\circ$ shaft roll, yaw/pitch invariance, 350 ms vs. 2000 ms speed/tempo invariance, sweep-vigor scaling, *Lumos* vs. *Nox* separability, and micro-bump rejection.

From the repository root:

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror \
    -Imain \
    main/gesture_normalize.cpp \
    test/test_gesture_normalize_host.cpp \
    -lm -o build_host_test

./build_host_test
```

Expected output:
```text
PASS [yaw_90]: ...
PASS [static_roll_180]: ...
PASS [dynamic_roll_180]: ...
PASS [speed_tempo_invariance]: ...
PASS [vigor_scale_invariance]: ...
PASS [lumos_vs_nox]: ...
PASS [stationary_rejection]: ...

ALL 64x4 2D NORMALIZATION & INVARIANCE TESTS PASSED!
```

Re-run this test any time you modify `WAND_SHAFT_AXIS_*`, trimming thresholds, or `gesture_normalize.cpp`.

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
   > **Applying `sdkconfig.defaults` changes:** ESP-IDF ignores edits to `sdkconfig.defaults` while an existing `sdkconfig` is present. Delete `sdkconfig` and re-run `idf.py set-target esp32s3` (or `idf.py fullclean` first if CMake reports a target mismatch).
3. Flash and open the serial monitor (`921600` bps over native USB-Serial/JTAG secondary console):
   ```bash
   idf.py -p COMx flash monitor
   ```
   *(Replace `COMx` with `/dev/ttyACM0` or `/dev/cu.usbmodem*` on Linux/macOS. Press `Ctrl+]` to exit the monitor.)*

   > **Manual ROM Download Mode recovery:** Normal flashing is hands-free because `VBUS` (`IO33`) pauses Auto Light-Sleep while plugged into USB-C and `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y` is enabled. If a crash or sleep bug ever locks the COM port, hold **BOOT**, tap **RST**, release **BOOT**, run `idf.py -p COMx flash`, and tap **RST** once after flashing to exit the hardware download-mode latch.

### What to Check in Serial Logs on First Boot
* `battery_fg: MAX17048 initialized (ver=0x0012, SOC=...%, V=...V, VBUS=1)` — confirms onboard I2C fuel gauge and USB `VBUS` sense.
* `gesture_task: BNO08x quaternion valid` — confirms 3 MHz SPI communication with the BNO085 at 100 Hz.
* `main: ESP-IDF Power Management enabled (DFS 40-160 MHz, light_sleep=0, vbus=1)` — confirms DFS is active while USB `VBUS` safely gates Auto Light-Sleep off (switches to `light_sleep=1, vbus=0` on battery).
* `wifi:pm start, type: 2` (`li: 3`) and `wifi_mgr: Got IP: ...` — confirms `WIFI_PS_MAX_MODEM` and fast static IP (or DHCP) bring-up.
* LED transitions from **Waking** fade-in to dim steady **Armed (`IDLE`)** after holding the wand still for ~250 ms.

---

## 3. Live 2D Visual Verification (`--verify-only`)

Before recording your dataset, verify that your physical BNO085 mounting axis and normalization produce clean, recognizable 2D spell shapes on your PC.

1. Ensure the wand is flashed with `#define WAND_CAPTURE_MODE 1` and the **Training Capture Server IP** (and port `5000`) is configured in the wand's `MagicWand-Setup` Web UI (`http://192.168.4.1/`).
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
