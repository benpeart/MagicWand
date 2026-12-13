# power_log.py — Measuring Battery Drain

[tools/power_log.py](power_log.py) · [All tools](README.md)

The battery wires can't take a meter in series, so current is worked out from the MAX17048 fuel gauge instead. Every build (retail too) keeps a power log in RTC memory ([main/power_log.h](../main/power_log.h)). It holds the last 48 records and survives deep sleep and restarts, but not power loss. Each record has the charge (at the gauge's full 1/256 % resolution) and the cell voltage:

| Record | Written | Also holds |
| --- | --- | --- |
| `W` wake | every boot, once the fuel gauge is up | why it booted (`motion`, `battery_check`, `sleep_test`, `restart`, ...) |
| `S` sleep | just before deep sleep | ms awake, split into on the table, in hand, armed and casting, plus ms with Wi-Fi connected and ms streaming readings (data collection; firmware from Dec 2026 on) |
| `C` check | hourly battery-check wake that goes straight back to sleep | ms awake for the check |

Each boot sends the whole log to `wand/<id>/power` (retained). [power_log.py](power_log.py) collects it into a CSV and works out the drain (no Python packages needed to collect; numpy for the per-state fit):

**Collecting runs on the home server**, around the clock: the `power-log` service next to the data-collection server ([collector/README.md](../collector/README.md)) appends to `~/docker/magicwand/data/power_log.csv`, and reconnects by itself if the broker restarts. When a new version adds a column, `collect` rewrites the CSV with it (old records keep their values, the new column empty) and keeps the previous file as `power_log.csv.bak`. To analyze, copy the CSV to the PC first:

```powershell
scp ben@MediaCenter:docker/magicwand/data/power_log.csv .
python tools/power_log.py analyze --capacity 350
```

The same service also keeps every boot's wake timings (`wand/<id>/boot_profile`, the record [boot_timing.py](boot_timing.md) reads) in `~/docker/magicwand/data/boot_profile.jsonl`, one JSON record per line with the time it arrived. The wand only keeps its latest record, so this is how a slow wake (after a night asleep, say) can be looked at afterwards. Change the file with `--boot-log`.

Collecting on a PC still works (`collect` skips records the CSV already has), for a wand whose broker isn't on the home server:

```powershell
python tools/power_log.py collect --broker <broker IP>     # leave running for days; Ctrl-C to stop
python tools/power_log.py collect --broker <broker IP> --once
```

* **Data-collection sessions aren't normal use.** Streaming every reading to the server keeps Wi-Fi busy, so `analyze` reports wakes that streamed apart from normal ones, and works out the per-state figures from normal wakes only. Wakes recorded before the firmware kept streaming time are shown as their own group, since they may include sessions.
* **NA** means there isn't enough data yet for a figure that means anything, and the line says what's missing: at least 3 h of hourly checks for deep sleep; 5 cycles and 1 % of charge used for an awake figure; 20 normal cycles for the per-state figures, each of which is shown only when it is positive and at least 3 times its +/- error. Older versions of this tool printed negative or impossible figures instead.

* **Use the wand normally, on battery.** Records made on USB power are left out (the cell is charging). If `collect` isn't running, records wait on the wand (about two days' worth while it lies untouched) and arrive at its next wake.
* **Deep sleep** comes from check-to-check intervals: an hour asleep each, far from any wake, so the gauge has settled. Leave the wand asleep overnight for a first figure.
* **Awake states** come from whole wake-and-sleep cycles, with each cycle's sleep taken off at the deep-sleep rate. The gauge lags under load (it reads low while the wand is awake and recovers while it sleeps), so single wakes say little; a dozen or more cycles are needed, and the figures settle over days. Boot time is counted with the time on the table: both last about the same every wake, so the fit can't separate them.
* **`--capacity`** converts %/h to mA. The fuel gauge reports percent, not mAh. Cheap 10440 cells sold as 600 mAh test at about 350 mAh, hence the default.
