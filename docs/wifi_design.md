# Magic Wand — Wi-Fi Connection Design

This document explains why the wand's Wi-Fi works the way it does and how to configure the network for it. The code is in `wifi_supervisor`, `wifi_policy`, `wifi_mgr` and `ha_task`.

## 1. Goals

| Goal | What it means for the wand |
| :--- | :--- |
| **Fast** | Pickup → IP in ≈ 200–400 ms after deep sleep or a cold boot, so the connection is ready before the first spell finishes |
| **Reliable** | Detects every failure mode (link loss, no IP, bad credentials, AP gone, stuck driver) and repairs it on its own, escalating only as far as needed |
| **Roams** | Moves to a stronger access point as the wand is carried around the house, without waiting for the link to die |
| **Low power** | No polling: a healthy connection costs zero CPU wakeups beyond modem-sleep beacons; failures back off; a network outage can never drain the battery |
| **Observable** | Publishes connection health and other diagnostics to Home Assistant so the wand can be checked on without a serial cable |
| **Recoverable setup** | A wand with no or wrong credentials always offers the setup portal when picked up |

Out of scope (possible later): multiple network names, enterprise authentication. Firmware updates over Wi-Fi are covered in [Firmware Updates](ota_updates.md).

## 2. Network Configuration (UniFi Dream Machine Pro)

The wand joins the **`IoT-2.4G`** SSID on the isolated IoT VLAN. The ESP32-S3 is a **Wi-Fi 4 (802.11b/g/n), 2.4 GHz-only, IPv4** client. These settings make the network work *for* it. Names follow UniFi Network 8/9; exact menu locations vary by version.

### 2.1 SSID `IoT-2.4G` settings (UniFi Network WiFi editor, Advanced = Manual)

This SSID is shared with your other IoT devices, so anything that could break them stays at its current value unless it clearly helps the wand.

| Section → setting | Set to | Why |
| :--- | :--- | :--- |
| Radio Band | **2.4 GHz** only (current) | The ESP32-S3 has no 5/6 GHz radio |
| Broadcasting APs | All (current) | Roaming needs every AP |
| **Roaming Assistance** → Fast Roaming (802.11r) | **Leave on** (current) | Your IoT devices already work with it, and the firmware uses FT-PSK for faster roams. Turn it off only if the wand shows roaming failures |
| Roaming Assistance → Handoff Suggestions (802.11v) | Either (greyed out here) | UniFi's controller-driven steering. Not needed: **BSS Transition** below provides the 802.11v support the wand uses |
| Hi-Capacity Tuning → Minimum Data Rate | **Off** (current) | Low rates help your other IoT devices at range; the wand's gain is small |
| Hi-Capacity Tuning → Multicast Filtering | Off (current) | Auto/Custom can break mDNS/SSDP discovery that other IoT devices or HA rely on |
| Hi-Capacity Tuning → Multicast to Unicast | Off (current) | No benefit for the wand |
| Hi-Capacity Tuning → **Proxy ARP** | **On** | The AP answers ARP requests for sleeping clients, so the gateway can always reach the wand and broadcast ARP doesn't wake it. Low risk for other devices |
| Hi-Capacity Tuning → Multicast Suppression | Off (current) | |
| IoT Optimization → Lock 2.4 GHz to Channel 6 (All APs) | **Off** | Puts every AP on one channel (co-channel contention for all 2.4 GHz clients). Instead, fix channels per AP (§2.2); the wand caches them |
| IoT Optimization → Force WiFi 4 Mode | Off | The ESP32-S3 handles Wi-Fi 6 beacons fine; this only helps very old clients |
| IoT Optimization → DTIM Interval Lock | Off, unless its tooltip says it is how the manual DTIM below gets pinned | See DTIM |
| **Security** → Security Protocol | **WPA2** (current) | WPA3 adds SAE handshake time to every pickup; WPA2/WPA3 mixed gains nothing for the wand |
| Security → PMF | **Disabled** (current) or Optional | The wand works with either. Keep Disabled because UniFi warns it can upset legacy IoT clients on this SSID |
| Security → Private Pre-Shared Keys / Hide WiFi Name | Off (current) | A hidden SSID slows scanning |
| Security → Client Device Isolation | Your choice | The wand only talks to the broker through the gateway, so isolation doesn't affect it |
| **Behavior Controls** → BSS Transition | **On** (current) | 802.11v: lets an AP steer the wand to a better AP |
| Behavior Controls → **Auto 802.11 DTIM Period** | **Uncheck, then set 2.4 GHz DTIM = 3** | The wand listens to every 3rd beacon (`listen_interval = 3`); DTIM 3 delivers broadcast traffic when it is listening. If another IoT device misbehaves (rare), go back to Auto |
| Behavior Controls → UAPSD, DNS Assistance, MAC filter, RADIUS MAC, Speed Limit | Off (current) | |
| Behavior Controls → Group Rekey Interval | Off / default (current) | |
| Behavior Controls → Show Access Point Name in Beacon | Optional **On** | Harmless; lets a future firmware version show the AP *name* (not just BSSID) in HA diagnostics |
| WiFi Blackout Schedule | Off | |

### 2.2 Access points (2.4 GHz radio)

| Setting | Recommended | Why |
| :--- | :--- | :--- |
| Channel width | **20 MHz** | 40 MHz on 2.4 GHz overlaps neighbors and is less robust at range |
| Channel | Fixed **1 / 6 / 11**, a different one on adjacent APs | The wand caches channels; nightly auto-optimization can move them (the wand recovers with a scan, but slower) |
| Transmit power | **Medium** (or Auto) | APs at High make clients stick to a distant AP; moderate overlap gives clean roams |
| Coverage target | ≥ −67 dBm wherever the wand is used | The firmware roams at −72 dBm |
| Minimum RSSI (client kick), if enabled | **Off** (or ≤ −80 dBm) | The wand roams on its own at −72 dBm; an aggressive kick causes needless disconnects |

### 2.3 VLAN, DHCP and firewall

| Item | Recommended |
| :--- | :--- |
| **DHCP reservation (Fixed IP)** | Reserve an address for the wand's MAC in UniFi. Leave the portal's static-IP fields empty. The firmware's "restore last IP" DHCP makes this almost as fast as a static IP, with no risk of a stale static address |
| Lease time | Default (24 h) or longer |
| **Firewall: IoT → HA** | Allow TCP **1883** (MQTT) from the wand (or the IoT VLAN) to the Home Assistant / Mosquitto host. Also allow 8883 if you later enable TLS. Return traffic is allowed as established/related |
| Firewall: IoT → dev PC | During training data capture only: allow TCP **5000** to the capture PC. The settings page and firmware uploads need nothing extra: the PC opens those connections (LAN → IoT, TCP 80) |
| Internet access | Not needed (no NTP; firmware updates are uploaded from the LAN). Blocking it for the wand is fine |
| mDNS reflector to IoT | Not needed (the broker is addressed by IP) |

### 2.4 Wi-Fi 6 and IPv6

* **Wi-Fi 6 (802.11ax):** no effect on the wand. The ESP32-S3 can't use it, and the AP stays backward compatible. Enable it if other devices benefit. (Wi-Fi 6 *Target Wake Time* would cut connected-idle power substantially, but only an 11ax client such as the ESP32-C6 can use it. That would mean a different module than the OMGS3.)
* **IPv6:** no benefit for the wand, and router advertisements plus multicast listener traffic cost wakeups. The firmware turns IPv6 off (`CONFIG_LWIP_IPV6=n`). Leave IPv6 **off on the IoT network**.

## 3. Architecture

```text
 gesture_task ──pickup / busy──►┐
 ha_task      ◄──stats─────────┤
                                ▼
 ┌──────────────┐  commands  ┌────────────────────┐   esp_wifi / esp_netif
 │ wifi_mgr     │───────────►│ wifi_supervisor    │──────────────────────► driver
 │ settings,    │◄───────────│ one task, one      │◄──── WIFI_EVENT / IP_EVENT
 │ portal, API  │  callbacks │ event queue, FSM   │      timers (esp_timer)
 └──────────────┘            └─────────┬──────────┘
                                       │ pure decisions
                                       ▼
                             ┌────────────────────┐
                             │ wifi_policy (.c)   │  host unit-tested
                             └────────────────────┘
```

| File | Responsibility |
| :--- | :--- |
| `main/wifi_mgr.cpp/.h` | Public networking API, the setup portal's web page and captive DNS, optional static IP |
| `main/wand_settings.cpp/.h` | Every user setting (Wi-Fi, Home Assistant/MQTT, portal, tuning): menuconfig defaults, NVS overrides, validation, the portal form's load/save |
| `main/settings_rules.c/.h` | Pure validation rules for setting values (device ID, WPA2 password, MQTT URI, IPv4, static-IP set). Host-tested (`test/test_settings_rules_host.c`) |
| `main/wifi_supervisor.cpp/.h` | Owns the radio (station and SoftAP), the known-AP table and the portal decision. A single FreeRTOS task receives every Wi-Fi/IP event, timer expiry and API request through one queue, so all connection state is single-threaded |
| `main/wifi_policy.c/.h` | Pure functions: disconnect-reason classification, known-AP table and candidate selection, backoff with jitter, repair-ladder progression, credential-failure tracking, portal and roam decisions. No ESP-IDF calls |
| `test/test_wifi_policy_host.c` | Host tests for every policy function (140 checks) |

The supervisor task blocks on its queue with no timeout while online.

## 4. Known-AP Table

Up to **8 entries** for the configured SSID:

| Field | Use |
| :--- | :--- |
| BSSID, channel | Direct connect without scanning; targeted scans |
| Last RSSI, last-seen | Ranking candidates |
| Success / failure counts | Prefer APs that work |
| Benched-until | A BSSID that refused or failed is skipped for **5 min** |

* Lives in RTC memory (survives deep sleep) and is mirrored to NVS (survives cold boots: resets, firmware updates and battery swaps).
* Written to NVS only when the table content changes, and at most once per successful connect, to limit flash wear.
* Cleared when the SSID or password changes.

## 5. Connection State Machine

```text
                ┌──────────── credentials saved ─────────────┐
   BOOT/WAKE ───┤                                             ▼
                └─ none ──► PORTAL                      FAST_CONNECT ──ok──► WAIT_IP ──IP──► ONLINE ◄──┐
                              ▲                              │ fail             │ 8 s / lost IP  │   │    │
                              │                              ▼                  ▼                │   ▼    │
                              │                        TARGETED_SCAN ──► FULL_SCAN              │ ROAMING┘
                              │                              │ fail           │ fail            │ disconnect
                              │                              ▼                ▼                 ▼
                              └── bad credentials / ── BACKOFF + REPAIR LADDER (§7) ◄────────────┘
                                  never connected this pickup
```

The diagram shows the logical flow. In the code the attempt kinds (fast connect, targeted scan, full scan) are rungs of the repair ladder (§7), and the supervisor states, reported as the **WiFi state** diagnostic, are: `stopped`, `no_credentials`, `connecting`, `scanning`, `waiting_for_ip`, `online`, `roam_scan`, `roam_btm`, `roam_switch`, `backoff`, `restarting`.

| Step | Entry action | Exit |
| :--- | :--- | :--- |
| `FAST_CONNECT` | Connect to the best known AP with BSSID + channel set (no scan) | Connected → `WAIT_IP`; failure → `TARGETED_SCAN`. The driver normally reports a failure within ~1–2 s; a 10 s watchdog covers the case where it reports nothing |
| `TARGETED_SCAN` | Active scan of known channels only (≈ 150 ms), pick the strongest non-benched BSSID of the SSID | Connect attempt; none found → `FULL_SCAN` |
| `FULL_SCAN` | Active scan of channels 1–11, rebuild the table, connect to the strongest | Fail → `BACKOFF` |
| `WAIT_IP` | Start the 8 s IP timer | Got IP → `ONLINE`; timeout → disconnect, count failure, `BACKOFF` |
| `ONLINE` | Reset failure counters, set the RSSI-low threshold, update the table | Disconnect → classify (§6); RSSI low → `ROAMING`; lost IP → `WAIT_IP` |
| `ROAMING` | §8 | Back to `ONLINE` (same or new AP) |
| `BACKOFF` | Wait (§7), then the next repair rung | → `FAST_CONNECT` / scan states |
| `PORTAL` | §9 | Credentials saved → reboot; timeout → `BACKOFF` or Wi-Fi off |
| `STOPPED` | Deep sleep or Wi-Fi intentionally off | Pickup / wake |

Important rules:
* **BSSID locking is per attempt.** The BSSID/channel is set for one targeted attempt and cleared afterwards, so the wand never stays bound to one AP.
* `esp_wifi_set_storage(WIFI_STORAGE_RAM)`: the driver never writes its config to flash; the wand's own NVS keys are the only copy.
* **At least 150 ms between attempts**, so a late event from the previous attempt can't be mistaken for the result of the next one.
* APs from the table that a scan of their channel didn't see are ranked last, so a fast connect never targets an AP that is known to be off the air.

## 6. Disconnect-Reason Handling

| Class | Reason codes (examples) | Action |
| :--- | :--- | :--- |
| **Link lost** | `BEACON_TIMEOUT`, `DISASSOC_DUE_TO_INACTIVITY`, `AUTH_EXPIRE`, `ASSOC_EXPIRE` | One immediate retry of the same AP, then `TARGETED_SCAN` |
| **AP missing** | `NO_AP_FOUND`, `NO_AP_FOUND_W_COMPATIBLE_SECURITY`, `NO_AP_FOUND_IN_AUTHMODE_THRESHOLD`, `NO_AP_FOUND_IN_RSSI_THRESHOLD` | Bench that BSSID; `TARGETED_SCAN`, then `FULL_SCAN` |
| **AP refused** | `ASSOC_TOOMANY`, `AP_TSF_RESET`, `DISASSOC_PWRCAP_BAD`, `SUPCHAN_BAD`, `ASSOC_FAIL`, `ASSOC_COMEBACK_TOO_LONG`, `CONNECTION_FAIL` | Bench that BSSID; try the next candidate |
| **Credentials** | `4WAY_HANDSHAKE_TIMEOUT`, `HANDSHAKE_TIMEOUT`, `AUTH_FAIL`, `MIC_FAILURE`, `802_1X_AUTH_FAILED` on **≥ 2 different APs** (or 3× on the only AP) | Stop retrying; open the portal (§9) |
| **Self-inflicted** | `ASSOC_LEAVE`, `AUTH_LEAVE` or `ROAMING` after our own disconnect (sleep, roam, portal, repair) | Ignore |
| Anything else | Including `BSS_TRANSITION_DISASSOC` (the AP steering us away, which the supplicant follows) | Treat as link lost |

`CONNECTION_FAIL` counts as *AP refused*, not *credentials*: the driver also reports it for radio-level failures, and treating it as a wrong password opened the portal on a healthy network. The wand also reports three reasons of its own: `no_ip` (DHCP timeout), `connect_timeout` (driver silent) and `lost_ip`.

The last reason code is kept for diagnostics (§11).

## 7. Backoff and Repair Ladder

**Backoff** between failed cycles: 0.5, 1, 2, 4, 8, 15, 30, 60 s (cap `WAND_WIFI_MAX_BACKOFF_S`), each ±20 % jitter. While disconnected the driver stays in modem sleep (`CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE`).

**Repair ladder.** The rung rises after each failed cycle, resets on `ONLINE`, and is never skipped:

| Rung | Action | Typical cause it fixes |
| :---: | :--- | :--- |
| 0 | Retry the same AP | Momentary interference |
| 1 | Targeted scan, best non-benched AP | Wand moved, AP rebooted |
| 2 | Full scan, cache ignored | AP changed channel, new AP |
| 3 | `esp_wifi_stop()` / `esp_wifi_start()` | Stuck driver state |
| 4 | Full Wi-Fi deinit/init (netif kept) | Corrupted driver/supplicant state |
| 5 | **Reboot**, only when the wand is idle (gesture state `IDLE`/`ON_TABLE`, not casting or capturing) and no supervisor reboot in the last 30 min. The reason is saved in RTC memory and reported after the restart | Anything else |

After rung 5 (or with the reboot not allowed), the supervisor stays at rung 4 with maximum backoff. When the wand is put down it deep-sleeps normally, and the next pickup starts fresh.

## 8. Roaming

| Trigger | Mechanism |
| :--- | :--- |
| `WIFI_EVENT_STA_BSS_RSSI_LOW` at the *roam threshold* setting (default −72 dBm) | `esp_wifi_set_rssi_threshold()`; no polling |
| AP-initiated 802.11v BSS Transition request | Handled by the supplicant (`btm_enabled = 1`) |

On an RSSI-low trigger:
1. Defer while the app is busy (casting or capturing, `wifi_mgr_set_app_busy(true)`); run as soon as it is idle.
2. Targeted scan, then a full scan if no candidate is found.
3. Roam only if a candidate is **≥ the *roam hysteresis* setting (default 8 dB)** stronger. First send an 802.11v BSS Transition query (if the AP supports it); otherwise do a legacy switch (set BSSID + reconnect, using 802.11r FT if the AP offers it).
4. If nothing better is found, lower the threshold by 5 dB (floor −90 dBm) so the trigger doesn't repeat every few seconds. The configured threshold is restored on the next connect or roam.
5. At least **60 s** between roams.

## 9. Setup Portal

**Trigger: pickups, not timers.** A *pickup* is boot/wake from deep sleep, or the gesture state leaving `ON_TABLE`. `gesture_task` reports it with `wifi_mgr_notify_pickup()`. The portal opens on a pickup when:

| Case | When the portal opens |
| :--- | :--- |
| No credentials (first flash, NVS erased) | **Immediately**, on every pickup |
| Credentials rejected (§6) | Immediately when detected, and on every later pickup until fixed |
| Credentials saved but the network is unreachable | Only after this pickup's attempt reaches rung 2 (full scan) with no connection (≈ 20–30 s). The network may just be down, so the wand tries first |

There is no periodic re-launch: the wand never wakes on its own to open the portal. Picking it up is the signal, and the LED shows **slow blue breathing** whenever the portal is up.

**While the portal is up:**
* SoftAP SSID `MagicWand-Setup-XXXX` (last 4 hex digits of the MAC, so several wands are distinguishable), **WPA2** with the *portal password* setting (8–63 characters; the menuconfig default is checked at build time, a value entered in the portal when it is saved). Captive DNS + web UI at `http://192.168.4.1/`.
* Deep sleep is blocked.
* With saved credentials and **no client connected to the portal**, the station retries quietly every 60 s; on success the portal closes. Retries pause while a phone is connected, because a station connect can change the SoftAP channel.

**Timeout:** after the *portal timeout* setting (default 5 min) **with no client associated**, the portal closes. The timer restarts whenever a client connects or makes a request, so it never closes on someone mid-setup. After closing: with saved credentials → `BACKOFF`; without → Wi-Fi off. Either way deep sleep is allowed again, and the next pickup reopens the portal.

**Saving:** validates every field first (nothing is written if any value is rejected; the phone shows which), writes NVS with every result checked, clears the known-AP table if the SSID or password changed, and reboots. Settings are read once at boot, so the reboot is what applies them.

**Form:** the page can change every setting in §13. A field shows the value saved on this wand, or is empty with the default as a grey placeholder; emptying a field returns it to the default. Passwords are never sent to the page: blank keeps the saved one. Static IP is an advanced option with IP, gateway, netmask and **DNS** fields; leave it empty when using a DHCP reservation. A **Firmware** section below the form shows the running version and uploads a new image ([Firmware Updates](ota_updates.md)).

**On the home network:** the same web server (one server, port 80) also runs while the wand is online **on USB power**, with *Web access on USB power* on, so settings can be changed and firmware uploaded from a PC on the LAN. Requests there need HTTP Basic authentication with the portal password (any user name); requests that arrive over the SoftAP don't, since joining it already took that password. On the LAN, unknown URLs get a plain 404 instead of the captive-portal redirect. Deep sleep is blocked while this is available; on battery the server only runs with the portal.

## 10. Power & Speed Configuration

| Setting | Value | Effect |
| :--- | :--- | :--- |
| `esp_wifi_set_storage` | `WIFI_STORAGE_RAM` | No flash writes on connect |
| Country | `US`, channels 1–11 (`esp_wifi_set_country_code("US", true)`) | Fewer channels to scan; legal TX power |
| Bandwidth | `WIFI_BW_HT20` | More robust at range |
| Power save | `WIFI_PS_MAX_MODEM`, `listen_interval = 3` | ≈ 1 mA connected-idle; pairs with DTIM 3 |
| `CONFIG_ESP_WIFI_SLP_BEACON_LOST_OPT` | y | Beacon-loss robustness under Auto Light-Sleep |
| `CONFIG_ESP_WIFI_11KV_SUPPORT`, `RRM`, `WNM` | y | 802.11k/v roaming |
| `CONFIG_ESP_WIFI_11R_SUPPORT` | y | FT when the AP enables it |
| `threshold.authmode` | `WIFI_AUTH_WPA2_PSK` when a password is set | No downgrade to open or WEP look-alikes |
| PMF | capable, not required | |
| `CONFIG_LWIP_DHCP_RESTORE_LAST_IP` | y | Near-static-IP speed with DHCP |
| `CONFIG_LWIP_DHCP_DOES_NOT_CHECK_OFFERED_IP` | y (a Kconfig choice in IDF 5.5, replacing the ARP check) | Removes the post-offer ARP probe delay |
| `CONFIG_LWIP_IPV6` | n | No RA/MLD wakeups; less RAM |
| Supervisor task | Blocks on its queue | Zero CPU wakeups while healthy |

## 11. Home Assistant Diagnostics

The wand sleeps most of the time, so diagnostics are published as **one retained JSON message**, `wand/<device_id>/diag`. They're sent on each MQTT connect, after notable events (roam, repair, credential problem), and at most every 5 min while awake. Each value becomes its own HA sensor through `value_template`, `entity_category: diagnostic`, with no `expire_after`, so HA shows the last known value while the wand sleeps. Topics are under a per-device prefix (`wand/<device_id>/…`) so a second wand doesn't collide. If the device ID is changed in the setup portal, the wand deletes the entities and retained state it published under the old ID (empty retained messages) before publishing the new ones.

| Group | Value | Why it's useful |
| :--- | :--- | :--- |
| Wi-Fi | RSSI (dBm), AP BSSID, channel | Signal and which AP serves each room |
| Wi-Fi | Connect time on last wake (ms) | Catches network changes that slow pickups |
| Wi-Fi | Reconnects, roams, repairs (per rung, since boot) | Reliability trend; rung 3+ points to driver or AP trouble |
| Wi-Fi | Last disconnect reason (text) | First thing to check when something's off |
| Wi-Fi | IP address | Confirms the DHCP reservation |
| Power | Battery %, cell voltage | Already published (%); voltage added |
| Power | Charge/discharge rate (%/h, MAX17048 `CRATE`) | Battery health and real drain while asleep |
| Power | Charging (USB present) | Binary sensor |
| System | Firmware version | In the HA device info (already) |
| System | Uptime, boot count, last reset reason (incl. supervisor reboots, brownout, watchdog) | Spots crashes and brownouts on a worn battery |
| System | Last crash: exception, task, address, backtrace, build (from the saved core dump) | Says what crashed on a sealed wand |
| System | Wakes from deep sleep (count) | Shows how often the wand is picked up |
| System | Minimum free heap | Catches leaks before they crash. It counts PSRAM too, so it can look healthy while internal RAM runs out; the collector's low-memory warning watches internal RAM ([data_collection.md §8](data_collection.md#8-admin-page)) |
| IMU | Sensor state (`starting` / `ok` / `stalled` / `not_found`), report timeouts, rotation-vector accuracy (0–3) | A missing or miswired BNO085, mechanical shock, or calibration drift |
| Spells | Cast / rejected counts (persisted) | Recognition quality over time |
| LED | LED driver OK / fault | Missing LP5813 or a config error |

**Diag fields** (`main/ha_task.cpp`): the diag document carries `rssi`, `wifi_state`, `bssid`, `channel`, `ip`, `connect_ms`, `reconnects`, `roams`, `wifi_restarts` (rungs 3–5), `last_disc`, `rebooted_for_repair`, `voltage`, `charge_rate`, `charging` (USB power), `battery_state`, `time_to_full`, `uptime_s`, `boots`, `wakes`, `reset_reason`, `last_crash`, `min_free_heap`, `led_driver`, `imu` (state), `imu_accuracy`, `imu_errors` (report timeouts), `cal_result`, `spells_cast` and `spells_rejected`. Battery % keeps its own retained topic. Bursts of events are coalesced to at most one diag message every 2 s. Discovery is retained and re-sent only when its content changes (hash stored in NVS, e.g. after a firmware update) or when Home Assistant announces a restart on `homeassistant/status`, so a normal wake publishes no discovery traffic.

**Commands from HA (button entities).** The wand is asleep most of the time, so commands go out with QoS 1 to `wand/<device_id>/cmd`, and the wand uses a **persistent MQTT session** (`clean_session = false`, fixed client ID). The broker then holds a button press until the next pickup, and the wand acts on it once it is awake and idle.

| Button | Effect |
| :--- | :--- |
| Calibrate IMU | Starts the guided BNO08x calibration as soon as the wand is held still in the hand (purple LED). Procedure: [setup_and_configuration.md](setup_and_configuration.md). The result is published as the *IMU calibration* diagnostic |
| Start Wi-Fi setup | Opens the setup portal (§9) while still connected, to move the wand to a new network |

## 12. API

`main/wifi_mgr.h` (full comments there) adds, beyond init/wait/is_connected/RSSI/sleep:

```c
void wifi_mgr_notify_pickup(void);             // gesture_task: leaving ON_TABLE (boot/wake counts via init)
void wifi_mgr_set_app_busy(bool busy);         // gesture_task: casting or calibrating; defers roam scans and the reboot rung
void wifi_mgr_request_portal(void);            // HA "Start WiFi setup" button
void wifi_mgr_get_stats(wifi_mgr_stats_t *out);
void wifi_mgr_set_change_callback(void (*cb)(void)); // ha_task: refresh diagnostics after notable events
```

`wifi_mgr_stats_t` holds the state name, connected/portal flags, RSSI, channel, BSSID, IP, last connect time, reconnect/roam counters, attempts per repair rung, the last disconnect reason (code and text), whether this boot was a repair reboot, and a change counter.

## 13. Settings

Every setting below can be changed **on the wand**, in the setup portal, by anyone with the portal password. menuconfig (*Magic Wand Settings (defaults)* in `main/Kconfig.projbuild`) only supplies the defaults a wand uses until a value is saved on it, or after the value is cleared in the portal. Firmware reads the effective values from `wand_settings_get()`, never the `CONFIG_` symbols.

Values are stored in NVS (`wand_cfg`); an absent key means "use the default". Each is validated when saved and again when loaded, and an invalid stored value falls back to its default with a warning.

| Portal field (NVS key) | menuconfig default | Rule |
| :--- | :--- | :--- |
| Wi-Fi network (`wifi_ssid`) | `WAND_WIFI_SSID` = empty (portal opens) | 1–32 characters |
| Wi-Fi password (`wifi_pass`) | `WAND_WIFI_PASSWORD` = empty | Empty (open) or 8–63 characters |
| Hostname (`hostname`) | `WAND_HOSTNAME` = `magic-wand` | 1–32 of letters, digits and `-`; not starting/ending with `-` (a valid DNS name). Sent to the router in DHCP, so it shows in the client list (with a static IP the router never learns it) |
| Device name (`dev_name`) | `WAND_DEVICE_NAME` = `Magic Wand` | 1–32 characters, no quotes or backslashes |
| Device ID (`dev_id`) | `WAND_DEVICE_ID` = `magic_wand_001` | 1–32 of `a-z 0-9 _ -`; unique per wand (topics, MQTT client ID, HA unique IDs) |
| MQTT broker URI (`mqtt_uri`) | `WAND_MQTT_URI` = `mqtt://192.168.2.145:1883` | `mqtt://`, `mqtts://`, `ws://`, `wss://` + host[:port] |
| MQTT username / password (`mqtt_user`, `mqtt_pass`) | `WAND_MQTT_USER` / `WAND_MQTT_PASSWORD` = empty | ≤ 63 characters |
| Portal password (`portal_pass`) | `WAND_PORTAL_PASSWORD` = `magicwand` | 8–63 characters |
| Portal timeout (`portal_to`) | `WAND_PORTAL_TIMEOUT_MIN` = 5 | 1–60 min |
| Roam threshold (`roam_rssi`) | `WAND_WIFI_ROAM_RSSI` = −72 | −90…−50 dBm |
| Roam hysteresis (`roam_hyst`) | `WAND_WIFI_ROAM_HYSTERESIS_DB` = 8 | 3–20 dB |
| DHCP timeout (`ip_to`) | `WAND_WIFI_IP_TIMEOUT_S` = 8 | 3–30 s |
| Maximum retry delay (`backoff`) | `WAND_WIFI_MAX_BACKOFF_S` = 60 | 5–600 s |
| Reboot as last repair step (`allow_rbt`) | `WAND_WIFI_ALLOW_REBOOT` = on | On / off |
| Static IP, gateway, netmask, DNS (`static_ip` …) | none (DHCP) | All of IP/gateway/netmask or none; gateway in the subnet; DNS optional |
| IMU calibration prompt (`cal_prompt`) | `WAND_IMU_CAL_PROMPT` = on | On / off |
| Training capture server / port (`cap_host`, `cap_port`) | `WAND_CAPTURE_HOST` = `192.168.1.198`, `WAND_CAPTURE_PORT` = 5000 | Host name or IPv4; 1–65535 |
| Web access on USB power (`web_usb`) | `WAND_WEB_ON_USB` = on | On / off; settings page and firmware upload on the home network (port 80, portal password) while on USB power; see [Firmware Updates](ota_updates.md) |
| Data collection server (`col_url`), development builds only (`WAND_COLLECTOR`) | `WAND_COLLECTOR_URL` = empty (captures go to the training capture server) | Empty, or `ws://` / `wss://` + host[:port][/path]; see [collector/README.md §3](../collector/README.md#3-point-the-wand-at-the-server) |
| Data collection wand token (`col_token`), development builds only | empty | Empty or 24–80 of letters, digits and `-_.~+/=`; must match `COLLECTOR_WAND_TOKEN` on the server. A secret: never shown |

The Wi-Fi and MQTT password defaults end up in `sdkconfig` in plain text, so keep them out of `sdkconfig.defaults` and version control, or leave them empty and use the portal.

## 14. Other `wifi_mgr` Behavior

* Stopping the portal waits for the captive-DNS task to release port 53, so the portal can re-open cleanly on the next pickup.
* The static-IP path also sets DNS (the saved server, or the gateway); parse errors fall back to DHCP with a warning. The form rejects a partial static-IP set.
* The setup page's scan doesn't disconnect the station (the portal may be open from HA while online); it retries if the driver is busy.
* Every NVS write on save is checked; a failure is reported to the phone instead of rebooting with half-saved settings.
* NVS is initialized once, by `wand_stats_init()` at the top of `app_main`.

**Known limits:**
* Rung 4 (driver de-init/init) keeps the existing netif objects and event handlers. It is untested on hardware against every IDF failure mode; if it ever misbehaves, rung 5 (reboot) still follows.
* Switching the radio between STA and APSTA when the portal opens or closes normally keeps the station associated. If the driver drops the link anyway, the disconnect is handled as *link lost* (immediate retry of the same AP), so it costs a reconnect, not a repair.

## 15. Verification

**Host:** `test/test_wifi_policy_host.c` covers reason classification, candidate ranking (benching, hysteresis), backoff/jitter bounds, ladder progression and reset, the portal decision and the roam decision. Build and run commands are in [build_and_test.md](build_and_test.md).

**On hardware** (log + HA diagnostics):

| Test | Expected |
| :--- | :--- |
| Erase NVS, pick up | Portal immediately, blue breathing; after 5 min idle closes; on the table → deep sleep; pick up → portal again |
| Wrong password saved | Credentials class detected within 2–3 attempts → portal |
| Power-cycle the AP while online | Link lost → retry/scan → back online within backoff; repairs counter increases |
| DHCP disabled on the VLAN | `WAIT_IP` timeout → ladder; no "connected without IP" |
| Walk between APs | `ROAMING` at ≈ −72 dBm, ≥ 8 dB better AP chosen; BSSID diagnostic changes |
| Deep-sleep wake near a different AP | Fast connect to the cached AP, then a roam if weak; or a targeted scan if the cached AP is gone |
| Cold boot (reset, update or battery swap) | Fast connect from the NVS-mirrored table (no full scan) |
| Router off for 10 min | Backoff caps at 60 s; deep sleep still happens on the table; reconnects when the router returns |
| Connect time | Pickup → IP ≈ 200–400 ms (fast path) |
