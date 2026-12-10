"""Works out the wand's current draw from its battery fuel gauge, without a meter.

The wand records the charge (MAX17048 SOC, 1/256 % resolution) and cell
voltage at every wake, every deep sleep and every hourly battery check, and
each sleep record says how the awake time was spent (main/power_log.h). Each
boot publishes the last 48 records to wand/<id>/power (retained).

  collect   Subscribes and appends new records to a CSV. Leave it running for
            days while the wand is used normally, on battery. Records made
            while it is not running are kept on the wand (48: about two days
            untouched) and arrive at its next wake.
  analyze   Works out the drain from the CSV, in %/h and in mA:
            - deep sleep, from the hour-long gaps between battery checks;
            - each awake state (on table, in hand, armed, casting), by fitting
              whole wake-and-sleep cycles (needs a dozen or more cycles).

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
          "table_ms", "hand_ms", "armed_ms", "cast_ms", "wifi_ms"]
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
            row.update(zip(["table_ms", "hand_ms", "armed_ms", "cast_ms", "wifi_ms"], ev[8:13]))
        rows.append(row)
    return rows


def collect(args):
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
    m = RetainMqtt(args.broker, client_id=f"power-log-{int(time.time())}")
    m.subscribe(topic)
    print(f"Collecting {topic} into {args.csv} ({len(seen)} records so far). Ctrl-C to stop.", flush=True)
    last_live = {}
    try:
        while True:
            t, payload = m.next_message(5 if args.once else 3600)
            if t is None:
                if args.once:
                    print("No record on the broker yet.")
                    break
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


def analyze(args):
    rows = load_csv(args.csv)
    if not rows:
        sys.exit(f"No records in {args.csv}: run 'collect' first.")
    cap = args.capacity

    def ma(rate):
        return rate / 100 * cap

    all_pairs = list(intervals(rows))
    pairs = [p[:4] for p in all_pairs if p[4]]
    span_h = sum(h for *_, h in pairs)
    print(f"{len(rows)} records, {len(pairs)} usable intervals on battery covering {span_h:.1f} h "
          f"(capacity {cap:.0f} mAh)\n")

    # Deep sleep: battery check to battery check (an hour asleep, far from any
    # wake, so the gauge has settled). Low-battery shutdown is kept apart.
    for label, kinds in (("Deep sleep (wake-on-motion)", "motion"), ("Low-battery shutdown", "shutdown")):
        sel = [(d, h) for a, b, d, h in pairs if a["kind"] == "C" and b["kind"] == "C"
               and a["detail"] == kinds and b["detail"] == kinds]
        if not sel:
            if kinds == "motion":
                print(f"{label}: no check-to-check intervals yet (leave the wand asleep a few hours)")
            continue
        d, h = sum(x for x, _ in sel), sum(y for _, y in sel)
        rate = d / h if h else 0
        print(f"{label}: {rate:.3f} %/h = {ma(rate):.2f} mA  "
              f"(drop {d:.2f} % over {h:.1f} h, {len(sel)} intervals)")
        if kinds == "motion" and rate > 0:
            print(f"  standby from full: {100 / rate / 24:.0f} days (to empty at this rate alone)")

    checks = [r for r in rows if r["kind"] == "C" and r["awake_ms"]]
    if checks:
        avg = sum(float(r["awake_ms"]) for r in checks) / len(checks)
        print(f"Battery-check wakes: {len(checks)}, awake {avg:.0f} ms each on average")

    # Awake: whole cycles from a wake to the next wake, so the gauge's lag
    # under load (it reads low while awake and recovers asleep) cancels out.
    cycles = []
    cur = None
    for a, b, d, h, ok in all_pairs:
        if a["kind"] == "W":
            cur = {"drop": 0.0, "sleep": 0.0, "other": 0.0, "awake": 0.0, **dict.fromkeys(STATES, 0.0),
                   "complete": False}
        if cur is None:
            continue
        if not ok:  # part of the cycle unknown: drop the whole cycle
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
        elif a["kind"] in ("S", "C") and b["kind"] in ("C", "W"):
            cur["sleep"] += h
        else:  # a restart without sleeping: awake, unknown state
            cur["other"] += h
            cur["awake"] += h
        if b["kind"] == "W":
            cur["complete"] = True
            cycles.append(cur)
            cur = None

    cycles = [c for c in cycles if c["complete"] and c["awake"] > 0]
    if not cycles:
        print("\nAwake: no complete wake-and-sleep cycles on battery yet.")
        return
    awake_h = sum(c["awake"] for c in cycles)
    print(f"\nAwake: {len(cycles)} wake-and-sleep cycles, {awake_h * 60:.1f} min awake in all:")
    for s in STATES + ["other"]:
        print(f"  {s:6s} {sum(c[s] for c in cycles) * 60:7.1f} min")

    try:
        import numpy as np
    except ImportError:
        print("Install numpy for the per-state fit (pip install numpy).")
        return
    # Boot and sleep entry ("other") last about the same every wake, as does the
    # 45 s on the table before sleep, so the fit can't tell them apart: both are
    # awake and idle, and are fitted together as "table".
    cols = ["sleep"] + STATES
    A = np.array([[c[k] + (c["other"] if k == "table" else 0) for k in cols] for c in cycles])
    y = np.array([c["drop"] for c in cycles])
    used = [i for i, k in enumerate(cols) if A[:, i].sum() > 0]
    A, cols = A[:, used], [cols[i] for i in used]
    if len(cycles) < 2 * len(cols):
        print(f"Per-state fit needs at least {2 * len(cols)} cycles (have {len(cycles)}).")
        return
    rates, *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = y - A @ rates
    print(f"\nPer-state fit over {len(cycles)} cycles (rms error {np.sqrt(np.mean(resid ** 2)):.3f} % per cycle):")
    for k, r in zip(cols, rates):
        print(f"  {k:6s} {r:8.3f} %/h = {ma(r):7.2f} mA")
    total_awake_rate = (y.sum() - rates[cols.index("sleep")] * A[:, cols.index("sleep")].sum()) / awake_h \
        if "sleep" in cols else y.sum() / awake_h
    print(f"  awake, all states together: {total_awake_rate:.2f} %/h = {ma(total_awake_rate):.1f} mA")
    print("A negative or wild figure means too little data for that state yet.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("collect", help="subscribe and append new records to the CSV")
    c.add_argument("--broker", required=True, help="MQTT broker host")
    c.add_argument("--device-id", default="magic_wand_001")
    c.add_argument("--once", action="store_true", help="take the retained record and exit")
    a = sub.add_parser("analyze", help="work out the drain per state from the CSV")
    a.add_argument("--capacity", type=float, default=350, help="cell capacity in mAh (default 350)")
    for p in (c, a):
        p.add_argument("--csv", default="power_log.csv", help="CSV file (default power_log.csv)")
    args = ap.parse_args()
    collect(args) if args.cmd == "collect" else analyze(args)


if __name__ == "__main__":
    main()
