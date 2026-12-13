# boot_timing.py — Measuring Wake Time

[tools/boot_timing.py](boot_timing.py) · [All tools](README.md)

How soon a picked-up wand can take a spell depends on how fast it wakes from deep sleep. The USB log can't show that, so every boot of a development build publishes one record with the time each step was reached, and this tool collects them. The record's fields are in [Build & Test: Measuring Wake Time](../docs/build_and_test.md#measuring-wake-time).

```powershell
python tools/boot_timing.py --broker <broker IP> --cycles 20            # timer wakes; median and worst case per step
python tools/boot_timing.py --broker <broker IP> --cycles 20 --quiet    # no logging on those boots, as on battery
python tools/boot_timing.py --broker <broker IP> --cycles 10 --motion   # motion can wake it too: counts false (early) wakes
python tools/boot_timing.py --broker <broker IP> --watch 10             # sends nothing: reports the next 10 real pickups
```

| Option | Default | Meaning |
| :--- | :--- | :--- |
| `--broker` | (required) | MQTT broker host |
| `--device-id` | `magic_wand_001` | The wand's device ID |
| `--cycles` | 10 | Sleep-and-wake cycles to time |
| `--sleep` | 3 | Seconds asleep per cycle |
| `--quiet` | off | No logging on the measured boots (logging costs about 50 ms per wake) |
| `--motion` | off | Keep wake-on-motion armed during the timed sleep; leave the wand still, since a wake before the timer is a false wake (`WOKE EARLY`) |
| `--watch N` | | Send nothing; report the next N real wake-on-motion boots |
| `--boot-offset` | 26 | ms before `app_main` for `--watch`, where no timer says when the chip woke (measure it on timer wakes) |
| `--timeout` | 60 | Seconds to wait for each boot record |
| `--csv FILE` | | Also write every cycle to this CSV |

**How it works:** for each cycle it sends `sleep_test <seconds> [quiet] [motion]` to `wand/<id>/cmd`. The wand goes into its normal wake-on-motion deep sleep, even on USB power, wakes on a timer and publishes its milestones to `wand/<id>/boot_profile` ([main/boot_profile.h](../main/boot_profile.h)). Needs a development build (`CONFIG_WAND_SLEEP_TEST`, on in `sdkconfig.defaults`, off in retail).

**`--watch`** is for real use on battery: unplug the wand, let it sleep (45 s on the table), pick it up, and repeat. It shows whether the BNO085 was resumed or had to be reset, and when the wand armed. Every real wake's record is also kept on the home server, without this tool running ([power_log.md](power_log.md)).

**Wake trace:** a development build also keeps every IMU reading of the first 5 s after a pickup and sends them once to `wand/<id>/wake_trace` (retained; [main/wake_trace.h](../main/wake_trace.h)). [wake_trace.py](wake_trace.py) shows them every 100 ms (rotation rate, linear acceleration, pitch, the BNO085's stability class, the detector state), with times on the same clock as the boot record:

```powershell
python tools/wake_trace.py --broker <broker IP>              # the latest pickup
python tools/wake_trace.py --broker <broker IP> --watch 3    # the next 3 pickups
python tools/wake_trace.py --broker <broker IP> --csv-dir traces   # also every reading, to CSV
```

No Python packages needed: a minimal MQTT client is included (and [power_log.py](power_log.md) uses it too).
