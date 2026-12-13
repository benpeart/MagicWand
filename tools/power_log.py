"""Works out the wand's current draw from its battery fuel gauge, without a meter.

The wand records the charge (MAX17048 SOC, 1/256 % resolution) and cell
voltage at every wake, every deep sleep and every hourly battery check, and
each sleep record says how the awake time was spent (main/power_log.h). Each
boot publishes the last 48 records to wand/<id>/power (retained).

  collect   Subscribes and appends new records to a CSV. Leave it running for
            days while the wand is used normally, on battery. Records made
            while it is not running are kept on the wand (48: about two days
            untouched) and arrive at its next wake. It also keeps every boot's
            wake timings (wand/<id>/boot_profile, see boot_timing.py) in a
            JSON-lines file next to the CSV (--boot-log), so a slow wake can be
            looked at afterwards; the wand only keeps its latest one.
  analyze   Works out the drain from the CSV, in %/h and in mA:
            - deep sleep, from the hour-long gaps between battery checks;
            - awake, from whole wake-and-sleep cycles, with wakes that streamed
              readings (data collection) kept apart from normal ones;
            - each awake state (on table, in hand, armed, casting), by fitting
              normal cycles (needs 20 or more).
            A figure there isn't enough data for shows NA, with what's missing.

The fuel gauge reports percent, not mAh, so mA = %/h / 100 * --capacity. The
Demon Fire 10440 is sold as 600 mAh, but cheap "600 mAh" 10440s test at about
350 mAh, so 350 is the default. Records made on USB power (charging) are left
out. A voltage-based gauge lags under load, so a single wake says little: the
figures settle as days of data accumulate.

Usage:  python tools/power_log.py collect --broker 192.168.2.145
        python tools/power_log.py collect --broker 192.168.2.145 --once
        python tools/power_log.py analyze --capacity 350
No packages needed for collect; analyze uses numpy for the per-state fit if present.
"""
import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boot_timing import Mqtt  # noqa: E402  (minimal MQTT client)

FIELDS = ["epoch", "seq", "kind", "t_s", "wall", "vbus", "soc_pct", "mv", "awake_ms", "detail",
          "table_ms", "hand_ms", "armed_ms", "cast_ms", "wifi_ms", "stream_ms"]
STATES = ["table", "hand", "armed", "cast"]


class RetainMqtt(Mqtt):
    """Mqtt that also tells whether the last message was a retained (old) copy."""

    last_flags = 0

    def _parse(self):
        if self.buf:
            self.last_flags = self.buf[0] & 0x0F
        return super()._parse()

    @property
    def retained(self):
        return bool(self.last_flags & 0x01)


def load_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def parse_events(msg):
    """Wand JSON -> list of CSV row dicts (wall time left empty)."""
    epoch = msg["epoch"]
    rows = []
    for ev in msg["events"]:
        kind, seq, t, vbus, soc, mv = ev[:6]
        row = dict.fromkeys(FIELDS, "")
        row.update(epoch=epoch, seq=seq, kind=kind, t_s=t, vbus=vbus, mv=mv or "",
                   soc_pct="" if soc is None else f"{soc / 256:.4f}")
        if kind == "W":
            row["detail"] = ev[6]
        elif kind == "C":
            row["awake_ms"], row["detail"] = ev[6], "shutdown" if ev[7] else "motion"
        elif kind == "S":
            row["awake_ms"], row["detail"] = ev[6], ev[7]
            # stream_ms: firmware from Dec 2026 on; older records leave it empty (unknown)
            row.update(zip(["table_ms", "hand_ms", "armed_ms", "cast_ms", "wifi_ms", "stream_ms"], ev[8:14]))
        rows.append(row)
    return rows


def upgrade_csv(path):
    """Rewrites a CSV made by an older version of this tool with today's columns
    (new ones empty), keeping every record. The old file is kept as <path>.bak."""
    if not os.path.exists(path):
        return
    with open(path, newline="") as f:
        header = next(csv.reader(f), [])
    if header == FIELDS:
        return
    rows = load_csv(path)
    unknown = [h for h in header if h not in FIELDS]
    if unknown:
        sys.exit(f"{path} has columns this version doesn't know ({', '.join(unknown)}): not touching it.")
    tmp = path + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, restval="")
        w.writeheader()
        w.writerows(rows)
    if len(load_csv(tmp)) != len(rows):
        sys.exit(f"Upgrading {path} lost records: left it as it was ({tmp} has the attempt).")
    os.replace(path, path + ".bak")
    os.replace(tmp, path)
    print(f"Upgraded {path} to the new columns ({len(rows)} records kept; the old file is {path}.bak)")


def last_boot_record(path):
    """The last record in the boot log, so a retained copy isn't stored twice."""
    if not os.path.exists(path):
        return None
    last = None
    with open(path, "rb") as f:
        for line in f:
            if line.strip():
                last = line
    if last is None:
        return None
    try:
        r = json.loads(last)
    except ValueError:
        return None
    r.pop("received", None)
    r.pop("retained", None)
    return r


def log_boot(path, payload, retained, last):
    """Appends one boot record (with the time it arrived) unless it is the one
    already stored. Returns the record, or None if it was skipped."""
    try:
        r = json.loads(payload)
    except ValueError:
        return None
    if not isinstance(r, dict) or r == last:
        return None
    row = {"received": datetime.now().isoformat(timespec="seconds"), "retained": retained, **r}
    with open(path, "ab") as f:
        f.write((json.dumps(row) + "\n").encode())
    return r


def collect(args):
    upgrade_csv(args.csv)
    boot_log = args.boot_log or os.path.join(os.path.dirname(os.path.abspath(args.csv)), "boot_profile.jsonl")
    last_boot = last_boot_record(boot_log)
    rows = load_csv(args.csv)
    seen = {(r["epoch"], int(r["seq"])) for r in rows}
    # Wall clock = RTC time + offset, per epoch; known only from a live message
    # (a retained copy may be hours old).
    offsets = {}
    for r in rows:
        if r["wall"]:
            offsets[r["epoch"]] = datetime.fromisoformat(r["wall"]).timestamp() - float(r["t_s"])

    new_file = not os.path.exists(args.csv)
    out = open(args.csv, "a", newline="")
    writer = csv.DictWriter(out, fieldnames=FIELDS)
    if new_file:
        writer.writeheader()

    topic = f"wand/{args.device_id}/power"
    boot_topic = f"wand/{args.device_id}/boot_profile"

    def connect():
        m = RetainMqtt(args.broker, client_id=f"power-log-{int(time.time())}")
        m.subscribe(topic)
        if not args.once:
            m.subscribe(boot_topic)
        return m

    m = connect()
    print(f"Collecting {topic} into {args.csv} ({len(seen)} records so far)"
          + ("" if args.once else f", and {boot_topic} into {boot_log}") + ". Ctrl-C to stop.", flush=True)
    last_live = {}
    try:
        while True:
            try:
                t, payload = m.next_message(5 if args.once else 3600)
            except (OSError, RuntimeError) as e:
                if args.once:
                    raise
                # Broker restarted or the network dropped: keep trying. Each message holds
                # the wand's last 48 records and the broker keeps the latest (retained), so
                # nothing is lost unless the wand writes more than 48 in the meantime.
                print(f"{datetime.now():%Y-%m-%d %H:%M:%S}  lost the broker ({e}); reconnecting", flush=True)
                while True:
                    time.sleep(30)
                    try:
                        m = connect()
                        break
                    except (OSError, RuntimeError):
                        pass
                print(f"{datetime.now():%Y-%m-%d %H:%M:%S}  reconnected", flush=True)
                continue
            if t is None:
                if args.once:
                    print("No record on the broker yet.")
                    break
                continue
            if t == boot_topic and payload:
                r = log_boot(boot_log, payload, m.retained, last_boot)
                if r is not None:
                    last_boot = r
                    print(f"{datetime.now():%Y-%m-%d %H:%M:%S}  boot record: {r.get('cause')}, "
                          f"armed at {r.get('armed')} ms", flush=True)
                continue
            if t != topic or not payload:
                continue
            msg = json.loads(payload)
            received = time.time()
            epoch = msg["epoch"]
            if not m.retained:
                offset = received - msg["now"]
                if epoch in last_live:
                    (w0, r0) = last_live[epoch]
                    if msg["now"] - r0 > 3600:
                        err = ((received - w0) / (msg["now"] - r0) - 1) * 100
                        print(f"  wand clock vs PC over {(msg['now'] - r0) / 3600:.1f} h: {err:+.2f} %")
                last_live[epoch] = (received, msg["now"])
                offsets[epoch] = offset
            added = 0
            for row in parse_events(msg):
                key = (row["epoch"], int(row["seq"]))
                if key in seen:
                    continue
                if epoch in offsets:
                    row["wall"] = datetime.fromtimestamp(offsets[epoch] + float(row["t_s"])).isoformat(
                        timespec="seconds")
                writer.writerow(row)
                seen.add(key)
                added += 1
            out.flush()
            last = msg["events"][-1] if msg["events"] else None
            soc = f"{last[4] / 256:.2f} %" if last and last[4] is not None else "?"
            print(f"{datetime.now():%Y-%m-%d %H:%M:%S}  {'retained' if m.retained else 'live    '}  "
                  f"+{added} records (now {len(seen)})  charge {soc}", flush=True)
            if args.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        out.close()


def intervals(rows):
    """Consecutive record pairs as (a, b, drop %, hours, usable). Not usable: on USB
    power, charged in between, or the charge unread. Gaps in seq are not bridged."""
    by_epoch = {}
    for r in rows:
        by_epoch.setdefault(r["epoch"], []).append(r)
    for recs in by_epoch.values():
        recs.sort(key=lambda r: int(r["seq"]))
        for a, b in zip(recs, recs[1:]):
            hours = (float(b["t_s"]) - float(a["t_s"])) / 3600
            if int(b["seq"]) != int(a["seq"]) + 1:
                yield a, b, 0.0, hours, False
                continue
            if not a["soc_pct"] or not b["soc_pct"] or a["vbus"] == "1" or b["vbus"] == "1":
                yield a, b, 0.0, hours, False
                continue
            drop = float(a["soc_pct"]) - float(b["soc_pct"])
            yield a, b, drop, hours, drop >= -0.5  # a bigger rise: charged in between


# Below these an estimate is shown as NA: the gauge's lag (it reads low under
# load and recovers in sleep) and resolution swamp anything smaller.
MIN_CYCLES = 5        # wake-and-sleep cycles behind an awake figure
MIN_DROP_PCT = 1.0    # charge used while awake behind an awake figure
MIN_SLEEP_H = 3.0     # hours of check-to-check deep sleep behind the sleep figure
MIN_T = 3.0           # a per-state figure must be at least this many times its +/- error


def cycles_of(all_pairs):
    """Whole cycles from a wake to the next wake, so the gauge's lag under load
    cancels out. Each: hours asleep and awake by state, % dropped, and hours
    streaming (None when the records predate streaming time)."""
    cycles, cur = [], None
    for a, b, d, h, ok in all_pairs:
        if a["kind"] == "W":
            cur = {"drop": 0.0, "sleep": 0.0, "other": 0.0, "awake": 0.0, "stream": 0.0,
                   **dict.fromkeys(STATES, 0.0)}
        if cur is None:
            continue
        if not ok:  # part of the cycle unknown (USB power, charging, a gap): drop it all
            cur = None
            continue
        cur["drop"] += d
        if a["kind"] == "W" and b["kind"] == "S":
            awake = float(b["awake_ms"]) / 3.6e6
            parts = {s: float(b[f"{s}_ms"] or 0) / 3.6e6 for s in STATES}
            for s in STATES:
                cur[s] += parts[s]
            cur["other"] += max(0.0, awake - sum(parts.values()))
            cur["awake"] += awake
            if b.get("stream_ms", "") == "" or cur["stream"] is None:
                cur["stream"] = None
            else:
                cur["stream"] += float(b["stream_ms"]) / 3.6e6
        elif a["kind"] in ("S", "C") and b["kind"] in ("C", "W"):
            cur["sleep"] += h
        else:  # a restart without sleeping: awake, unknown state
            cur["other"] += h
            cur["awake"] += h
        if b["kind"] == "W":
            cycles.append(cur)
            cur = None
    return [c for c in cycles if c["awake"] > 0]


def analyze(args):
    rows = load_csv(args.csv)
    if not rows:
        sys.exit(f"No records in {args.csv}: run 'collect' first.")
    cap = args.capacity

    def ma(rate):
        return rate / 100 * cap

    def line(label, rate=None, err=None, na=None):
        if na:
            print(f"  {label:<26} NA   {na}")
        elif err is None:
            print(f"  {label:<26} {rate:6.2f} %/h = {ma(rate):6.1f} mA")
        else:
            print(f"  {label:<26} {rate:6.2f} %/h = {ma(rate):6.1f} mA  (+/- {ma(err):.1f} mA)")

    all_pairs = list(intervals(rows))
    pairs = [p[:4] for p in all_pairs if p[4]]
    span_h = sum(h for *_, h in pairs)
    print(f"{len(rows)} records, {len(pairs)} usable intervals on battery covering {span_h:.1f} h "
          f"(capacity {cap:.0f} mAh)")
    print(f"NA: not enough data for a meaningful figure yet (the line says what's missing).\n")

    # Deep sleep: battery check to battery check (an hour asleep, far from any
    # wake, so the gauge has settled). Low-battery shutdown is kept apart.
    print("Asleep:")
    sleep_rate = None
    for label, kind in (("deep sleep (wake-on-motion)", "motion"), ("low-battery shutdown", "shutdown")):
        sel = [(d, h) for a, b, d, h in pairs if a["kind"] == "C" and b["kind"] == "C"
               and a["detail"] == kind and b["detail"] == kind]
        d, h = sum(x for x, _ in sel), sum(y for _, y in sel)
        if kind == "shutdown" and not sel:
            continue
        if h < MIN_SLEEP_H:
            line(label, na=f"only {h:.1f} h of hourly checks; needs {MIN_SLEEP_H:.0f} h "
                           "(leave the wand asleep, on battery, for a few hours)")
        elif d <= 0:
            line(label, na=f"no measurable drop over {h:.1f} h yet")
        else:
            line(label, d / h)
            if kind == "motion":
                sleep_rate = d / h
                print(f"  {'':<26} {len(sel)} hours; from full: {100 / sleep_rate / 24:.0f} days "
                      "(to empty at this rate alone)")
    checks = [r for r in rows if r["kind"] == "C" and r["awake_ms"]]
    if checks:
        avg = sum(float(r["awake_ms"]) for r in checks) / len(checks)
        print(f"  battery-check wakes: {len(checks)}, awake {avg:.0f} ms each on average")

    cycles = cycles_of(all_pairs)
    groups = [
        ("not streaming", [c for c in cycles if c["stream"] == 0]),
        ("streaming (collection)", [c for c in cycles if c["stream"]]),
        ("streaming not recorded", [c for c in cycles if c["stream"] is None]),
    ]
    print(f"\nAwake ({len(cycles)} wake-and-sleep cycles on battery; the sleep in each is taken off "
          "at the deep-sleep rate):")
    if sleep_rate is None:
        print("  NA: needs the deep-sleep figure first.")
        return
    for label, cs in groups:
        if not cs:
            if label != "streaming not recorded":
                line(label, na="no cycles yet")
            continue
        awake_h = sum(c["awake"] for c in cs)
        used = sum(c["drop"] - sleep_rate * c["sleep"] for c in cs)
        what = f"({len(cs)} cycles, {awake_h * 60:.0f} min awake, {used:.2f} % used)"
        if len(cs) < MIN_CYCLES:
            line(label, na=f"only {len(cs)} cycles; needs {MIN_CYCLES}")
        elif used <= 0:
            line(label, na="came out negative: the gauge's noise is still larger than the drain")
        elif used < MIN_DROP_PCT:
            line(label, na=f"only {used:.2f} % of charge used awake; needs {MIN_DROP_PCT:.0f} % "
                           "for the gauge to measure it")
        else:
            line(label, used / awake_h)
            print(f"  {'':<26} {what}")
    if groups[2][1]:
        print("  (\"Streaming not recorded\": firmware older than Dec 2026, which may include collection"
              " sessions.)")

    # Per state, only from cycles known not to stream: streaming keeps Wi-Fi busy
    # in whichever state the wand is in, which would be blamed on that state.
    # Boot and sleep entry ("other") come with every wake, like the ~45 s on the
    # table before sleep, so they are counted as table.
    cs = groups[0][1]
    print("\nAwake, per state (cycles without streaming only):")
    need = MIN_CYCLES * len(STATES)
    if len(cs) < need:
        for s in STATES:
            line(s, na=f"needs {need} cycles without streaming; has {len(cs)}" if s == STATES[0] else "(same)")
        return
    try:
        import numpy as np
    except ImportError:
        print("  Install numpy for the per-state figures (pip install numpy).")
        return
    A = np.array([[c[s] + (c["other"] if s == "table" else 0) for s in STATES] for c in cs])
    y = np.array([c["drop"] - sleep_rate * c["sleep"] for c in cs])
    rates, *_ = np.linalg.lstsq(A, y, rcond=None)
    dof = max(1, len(cs) - len(STATES))
    s2 = float(((y - A @ rates) ** 2).sum()) / dof
    errs = np.sqrt(np.clip(np.diag(s2 * np.linalg.pinv(A.T @ A)), 0, None))
    for s, r, e, t in zip(STATES, rates, errs, A.sum(axis=0)):
        if t * 60 < 1:
            line(s, na=f"less than a minute in this state ({t * 3600:.0f} s)")
        elif r <= 0:
            line(s, na="came out negative: too little variety in how long cycles spend in each state")
        elif r < MIN_T * e:
            line(s, na=f"too uncertain ({ma(r):.0f} +/- {ma(e):.0f} mA): needs more cycles that differ in "
                       f"time spent {s}")
        else:
            line(s, r, e)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("collect", help="subscribe and append new records to the CSV")
    c.add_argument("--broker", required=True, help="MQTT broker host")
    c.add_argument("--device-id", default="magic_wand_001")
    c.add_argument("--once", action="store_true", help="take the retained record and exit")
    c.add_argument("--boot-log", help="JSON-lines file for the boot records "
                   "(default: boot_profile.jsonl next to the CSV)")
    a = sub.add_parser("analyze", help="work out the drain per state from the CSV")
    a.add_argument("--capacity", type=float, default=350, help="cell capacity in mAh (default 350)")
    for p in (c, a):
        p.add_argument("--csv", default="power_log.csv", help="CSV file (default power_log.csv)")
    args = ap.parse_args()
    collect(args) if args.cmd == "collect" else analyze(args)


if __name__ == "__main__":
    main()
