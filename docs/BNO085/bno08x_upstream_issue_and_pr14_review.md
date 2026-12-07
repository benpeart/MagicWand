# Upstream GitHub Issue Draft — `myles-parfeniuk/esp32_BNO08x`

> **Target repository:** `myles-parfeniuk/esp32_BNO08x`  
> **Title:** Fix SPI/HAL/concurrency bugs and add optional `PS0/WAKE`, wake-on-motion sleep, and `SignificantMotion` / `StabilityDetector` / `PickupDetector` reports

---

## Summary

While integrating `esp32_BNO08x` into a battery-powered ESP32-S3 + BNO085 gesture device (deep sleep with wake-on-motion), we audited the driver and vendored CEVA `SH2` sources and identified several clear bugs (including a 4-byte SPI RX buffer overflow, missed-edge `HINTN` timeouts, a `dynamic_calibration_enable()` bitmask overwrite, and callback thread-safety issues) alongside enhancements needed for reliable, ultra-low-power SPI wake-on-motion deep sleep.

All fixes and enhancements have been implemented in a backwards-compatible commit that follows the existing `BNO08x` / `BNO08xRpt` architecture and `.clang-format` conventions.

---

## Bug Reports

### 1. Critical: 4-byte SPI RX buffer overflow in `BNO08xSH2HAL::spi_read_sh2_packet_body()`
* **Location:** `source/BNO08xSH2HAL.cpp`
* **Cause:** `spi_read_sh2_packet_header()` already reads the 4-byte SHTP header into `pBuffer[0..3]` and returns `packet_sz`, which per SHTP includes the 4-byte header. `spi_read_sh2_packet_body()` then writes `packet_sz` bytes into `pBuffer + 4` instead of `packet_sz - 4` bytes. On max-length SHTP packets (`packet_sz == len`), this overflows `shtp_t::inBuffer` by 4 bytes and clocks 4 trailing garbage bytes on every SPI read. Additionally, `spi_read()` did not guard against `packet_sz < 4`.
* **Fix:** Guard `packet_sz < 4U` in `spi_read()`, and transfer `(packet_sz - 4U) * 8` bits in `spi_read_sh2_packet_body()` (returning early when `packet_sz <= 4U`).

### 2. Chip Select (`CS`) left asserted LOW on SPI transmit failure
* **Location:** `source/BNO08xSH2HAL.cpp` (`spi_write()`)
* **Cause:** If `spi_device_polling_transmit()` returns non-`ESP_OK`, `spi_write()` returns `0` immediately before `gpio_set_level(imu->imu_config.io_cs, 1)`, leaving `CS` stuck LOW and breaking subsequent SPI transactions.
* **Fix:** Always de-assert `CS` HIGH before checking the transmit result.

### 3. Missed falling edge on `HINTN` causes 500 ms timeouts and forced hard resets
* **Location:** `source/BNO08x.cpp` (`wait_for_hint()`, `sh2_HAL_service_task()`)
* **Cause:** `io_int` uses `GPIO_INTR_NEGEDGE`. When the BNO08x holds `HINTN` LOW continuously for back-to-back packets (e.g., command ACKs or burst reports), no second falling edge occurs. `sh2_HAL_service_task()` calls `sh2_service()` once and blocks forever, and `wait_for_hint()` waits for a new edge until the 500 ms timeout triggers `hardware_reset()`.
* **Fix:** Check `gpio_get_level(imu_config.io_int) == 0` in `wait_for_hint()` before blocking, and loop `sh2_service()` inside `sh2_HAL_service_task()` while `HINTN` remains LOW (clearing `EVT_GRP_BNO08x_TASK_HINT_ASSRT_BIT` prior to draining so new edges during the last read are never lost).

### 4. `BNO08x::dynamic_calibration_enable()` overwrites previously enabled sensor flags
* **Location:** `source/BNO08x.cpp`, `include/BNO08xGlobalTypes.hpp`
* **Cause:** `dynamic_calibration_disable()` performs read-modify-write (`sh2_getCalConfig()` → clear bits → `sh2_setCalConfig()`), whereas `dynamic_calibration_enable()` passed the single enum value directly to `sh2_setCalConfig()`. Calling `dynamic_calibration_enable(accelerometer)` followed by `dynamic_calibration_enable(gyro)` silently disabled accelerometer calibration! Also `BNO08xCalSel` lacked `operator|` / `operator&` for combining flags.
* **Fix:** Perform read-modify-write OR in `dynamic_calibration_enable()` (short-circuiting `BNO08xCalSel::all`), and add `constexpr` `operator|` and `operator&` for `BNO08xCalSel`.

### 5. Uninitialized SH-2 timestamps & broken `get_time_us()` rollover
* **Location:** `source/BNO08xSH2HAL.cpp` (`spi_read()`, `get_time_us()`), `source/BNO08x.cpp` (`hint_handler()`)
* **Cause:**
  * `spi_read()` never assigned `*t_us`, leaving `sh2_SensorEvent_t::timestamp_uS` uninitialized/bogus.
  * `get_time_us()` did `if (time_us > UINT32_MAX) time_us -= UINT32_MAX;` (off-by-1 and fails after >2 rollovers / ~2.4 hours).
* **Fix:** Capture `last_hint_ts_us = static_cast<uint32_t>(esp_timer_get_time())` inside `hint_handler()`, populate `*t_us` in `spi_read()`, and return `static_cast<uint32_t>(esp_timer_get_time())` directly in `get_time_us()`.

### 6. `cb_task()` spurious `rpt_ID = 0` invocation & `register_cb()` data race
* **Location:** `source/BNO08x.cpp`, `source/BNO08xRpt.cpp`
* **Cause:**
  * `cb_task()` looped with `do { invoke(); xQueueReceive(); }`, firing every registered callback with `rpt_ID = 0` once on startup before any report arrived.
  * `data_proc_task()` also checked `queue_rx_success` before blocking and `deinit_tasks()` sent an uninitialized `sh2_SensorEvent_t`.
  * `register_cb()` pushed into `sync_ctx.cb_list` without `lock_user_data()` while `cb_task()` iterated `sync_ctx.cb_list` unlocked.
* **Fix:** Receive from queues before processing/invoking; snapshot `cb_list` under `lock_user_data()` before invoking callbacks; lock `lock_user_data()` in `register_cb()` and `handle_sensor_report()`; zero-initialize `empty_event` in `deinit_tasks()`.

### 7. `handle_sensor_report()` / `disable_all_reports()` / `re_enable_reports()` abort & reset-recovery bugs
* **Location:** `source/BNO08x.cpp`, `include/report/BNO08xRpt.hpp`, `source/BNO08xRpt.cpp`
* **Cause:**
  * `usr_reports.at(rpt_ID)` aborts if the BNO08x emits any unmapped report ID.
  * `re_enable_reports()` iterated `sync_ctx.en_report_ids` without locking and called `rpt->enable(rpt->period_us)` with default config, silently dropping custom `wakeupEnabled`, `alwaysOnEnabled`, and `changeSensitivityEnabled` flags after an IMU reset.
* **Fix:** Use `usr_reports.find(rpt_ID)` everywhere; store `last_cfg` in `BNO08xRpt` and pass it in `re_enable_reports()` over a locked snapshot of `en_report_ids`.

### 8. Additional driver & SH2 bugs
* `BNO08xRpt::has_new_data()`: non-atomic `xEventGroupGetBits()` + `xEventGroupClearBits()` can lose a report arriving between calls → replaced with single atomic `xEventGroupClearBits() & rpt_bit`.
* `BNO08xRpt::disable()`: held `data_lock` across a 30 ms `vTaskDelay()`, stalling `data_proc_task()` → moved delay outside `lock_user_data()`.
* `BNO08x::deinit_tasks()`: `uint8_t TASK_DELETE_TIMEOUT_MS = HOST_INT_TIMEOUT_DEFAULT_MS` truncated `500` to `244` → widened to `uint16_t`.
* `BNO08x::deinit_hint_isr()`: never cleared `init_status.isr_service = false`.
* `BNO08x::soft_reset()` & `dynamic_calibration_data_clear_ram()`: checked only `EXT_RST` instead of `INT_RST` (or `EXT_RST`).
* `BNO08x::print_product_ids()`: printed `product_IDs.entry->...` (index 0) on every loop iteration instead of `product_IDs.entry[i]`.
* `SH2/sh2.c`: `setSensorConfigStart()` read `pSh2->opData.getSensorConfig.pConfig` instead of `setSensorConfig.pConfig`, and `setFrsStart()` read `pSh2->opData.getFrs.frsType` instead of `setFrs.frsType`.
* `queue_rx_sensor_event`: increased depth from 10 to 24 to absorb multi-report SH-2 bursts without dropping events.

---

## Enhancement Requests (Implemented Backwards-Compatibly)

### 1. Optional `PS0/WAKE` GPIO support for SPI mode (`io_wake`)
Per BNO08x datasheet §1.2.4.3 and §6.5.4, in SPI mode `PS0/WAKE` must be HIGH across `NRST` to select SPI, and pulsed LOW (`t_wk` ≈ 150 µs) to wake a sleeping/idle BNO08x so it asserts `HINTN` for host-initiated SPI writes. Without `PS0/WAKE`, calling `disable_all_reports()` or `sleep()` leaves subsequent `spi_write()` calls timing out after 500 ms and triggering a hard reset.
* Added `CONFIG_ESP32_BNO08X_GPIO_WAKE` (`default -1` / `GPIO_NUM_NC` so existing users are unaffected) and trailing optional `gpio_num_t io_wake = GPIO_NUM_NC` on `bno08x_config_t`.
* `init_gpio()` and `toggle_reset()` drive `io_wake` HIGH before reset release.
* `BNO08xSH2HAL::spi_write()` calls `imu->pulse_wake()` (200 µs active-LOW pulse) when `io_wake != GPIO_NUM_NC` and `HINTN` is currently HIGH.

### 2. Extended report event groups & wake-capable motion reports
FreeRTOS 32-bit `EventBits_t` only permits 24 user bits (`0..23`). Adding reports past bit 23 overflows into FreeRTOS control bits (`0xFF000000`).
* Added `evt_grp_rpt_en_ext` and `evt_grp_rpt_data_available_ext` in `bno08x_sync_ctx_t` with transparent dispatch in `BNO08xRpt`.
* Added three wake-capable reports matching the existing `BNO08xRpt` pattern (each including `BNO08xAccuracy accuracy`):
  * `rpt.stability_detector` (`SH2_STABILITY_DETECTOR`, `0x1C`) — **0.13 mA** accel-only; ideal for table-to-hand pickup wakeup.
  * `rpt.pickup_detector` (`SH2_PICKUP_DETECTOR`, `0x1B`) — accel-only level-to-not-level pickup detector.
  * `rpt.significant_motion` (`SH2_SIGNIFICANT_MOTION`, `0x12`) — one-shot Android significant motion detector (~0.54 mA).

### 3. First-class `enter_wake_on_motion_sleep()` & `wake_from_sleep()` helpers
* `bool enter_wake_on_motion_sleep(BNO08xWakeSource source = BNO08xWakeSource::STABILITY_DETECTOR, uint32_t settle_timeout_ms = 500UL, uint32_t report_interval_us = 100000UL)`
  * Configures the chosen wake sensor with `wakeupEnabled = true`, `alwaysOnEnabled = true`, `changeSensitivityEnabled = true`.
  * Calls `sh2_devSleep()`, drains all residual SHTP ACKs/packets until `HINTN` stays continuously HIGH for 50 ms, disables the `HINTN` ISR under `sh2_HAL_lock`, and verifies `HINTN` is still HIGH before returning `true` (so the host MCU can safely arm active-LOW `EXT0` deep sleep without racing `sh2_HAL_service_task()`).
  * Works cleanly both **with** `PS0/WAKE` wired (disables all reports first) and **without** `PS0/WAKE` (issues wake-sensor config + `sh2_devSleep()` while periodic `HINTN` pulses are still alive).
* `bool wake_from_sleep()` re-enables `HINTN` ISR and sends `sh2_devOn()` for light-sleep or aborted-sleep recovery.

---

## Review of Upstream PR #14 (`myles-parfeniuk/esp32_BNO08x#14`)

We reviewed PR #14 (*"Added low power mode, significant motion detection, and burst read"*) to ensure our changes align cleanly and avoid introducing regressions:

1. **`idf_component.yml` points to a personal fork (`notwillhynds/esp32_BNO08x`)** — Must not be merged as-is into upstream `myles-parfeniuk/esp32_BNO08x`.
2. **`BNO08xRptSignificantMotion` (`bno08x_significant_motion_t`)** — PR #14's implementation cleanly matches the `BNO08xRpt` class hierarchy and bit allocation (`EVT_GRP_RPT_SIGNIFICANT_MOTION_BIT = 1UL << 22U`), which we kept identical for compatibility! Two small improvements we made over PR #14:
   * Added `BNO08xAccuracy accuracy` to `bno08x_significant_motion_t` (populated from `sensor_val->status`), consistent with all other report structs in `BNO08xGlobalTypes.hpp`.
   * Added `evt_grp_rpt_en_ext` / `evt_grp_rpt_data_available_ext` so adding further reports (`stability_detector` on bit 23, `pickup_detector` on ext bit 0) does not collide with FreeRTOS's 24-bit `EventBits_t` limit.
3. **`enter_low_power_mode()` / `exit_low_power_mode()` power & correctness issues in PR #14:**
   * PR #14 avoids calling `sh2_devSleep()` specifically because without `PS0/WAKE`, SPI writes fail after sleep—instead it leaves the hub awake running `linear_accelerometer` (which keeps the **gyroscope** running via 6-axis fusion at **~11 mA**, defeating low-power sleep!). Adding optional `PS0/WAKE` (`io_wake`) solves the root cause so `sh2_devSleep()` + accel-only `SH2_STABILITY_DETECTOR` runs at **~0.13 mA**.
   * `SH2_SIGNIFICANT_MOTION` uses Android step-detector semantics (5 steps + high threshold by default), making it unreliable for stationary pickup wake unless FRS `0xC274` is retuned; `SH2_STABILITY_DETECTOR` (`0x1C`) is a better default for pickup-from-table wakeup while still supporting `SIGNIFICANT_MOTION`, `PICKUP_DETECTOR`, and `SHAKE_DETECTOR`.
   * PR #14 saves `saved_enabled_reports` on `enter_low_power_mode()` but never restores them in `exit_low_power_mode()`.
   * PR #14 does not drain `HINTN` HIGH or suspend the `HINTN` ISR before host deep sleep, leaving a race condition with `sh2_HAL_service_task()` and `EXT0` wakeup.
4. **`burst_read()` issues in PR #14:**
   * Calls `data_available()` twice on sample `0` (dropping every other sample on the first iteration).
   * If `data_available()` times out mid-burst, `samples_collected` never increments and the `while (samples_collected < sample_count)` loop spins indefinitely.
   * Does not return or buffer the collected samples—all samples except the final one are overwritten unless a callback is registered.
