"""Shows what the IMU reported in the first seconds after the wand was picked up.

After a wake by motion, a development build keeps every IMU reading of the
first 5 s and sends them once to wand/<id>/wake_trace (retained; see
main/wake_trace.h). This prints them every 100 ms (rotation rate, linear
acceleration, pitch, the BNO085's stability class and the detector state) and
can save every reading to a CSV. Boot-profile times (tools/boot_timing.py) use
the same clock: ms since the chip started.

Usage:  python tools/wake_trace.py --broker 192.168.2.145              # the latest trace, then exit
        python tools/wake_trace.py --broker 192.168.2.145 --watch 3    # wait for the next 3 pickups
        python tools/wake_trace.py --broker 192.168.2.145 --csv-dir traces
No packages needed: the minimal MQTT client in boot_timing.py is used.
"""
import argparse
import base64
import json
import math
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boot_timing import Mqtt  # noqa: E402

STABILITY = {0: "unknown", 1: "ON_TABLE", 2: "stationary", 3: "stable", 4: "motion"}
STATE = {0: "settling", 1: "ARMED", 2: "active", 3: "completing", 4: "cooldown"}
FIELDS = ["t_ms", "gx", "gy", "gz", "ax", "ay", "az", "qw", "qx", "qy", "qz", "stability", "state"]


def decode(msg):
    """Rows as dicts in SI units (rad/s, m/s^2, unit quaternion)."""
    fmt = msg.get("fmt", "<H3h3h4hBB")
    size = struct.calcsize(fmt)
    raw = base64.b64decode(msg["data"])
    rows = []
    for i in range(len(raw) // size):
        v = struct.unpack_from(fmt, raw, i * size)
        rows.append({"t_ms": v[0], "gx": v[1] / 1000, "gy": v[2] / 1000, "gz": v[3] / 1000,
                     "ax": v[4] / 1000, "ay": v[5] / 1000, "az": v[6] / 1000,
                     "qw": v[7] / 30000, "qx": v[8] / 30000, "qy": v[9] / 30000, "qz": v[10] / 30000,
                     "stability": v[11], "state": v[12]})
    return rows


def pitch_deg(r):
    """Shaft (-x) pitch above horizontal, as the firmware computes it."""
    w, x, y, z = r["qw"], r["qx"], r["qy"], r["qz"]
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1
    w, x, y, z = w / n, x / n, y / n, z / n
    uz = -2 * (x * z - w * y)
    return math.degrees(math.asin(max(-1.0, min(1.0, uz))))


def show(msg, csv_dir=None):
    rows = decode(msg)
    print(f"\nWake trace, boot {msg.get('cycle')}: {len(rows)} readings")
    if not rows:
        return
    print(f"{'t ms':>6} {'rotation':>9} {'lin acc':>8} {'pitch':>6}  {'stability':10} state")
    print(f"{'':>6} {'rad/s':>9} {'m/s2':>8} {'deg':>6}")
    next_t = rows[0]["t_ms"]
    for r in rows:
        if r["t_ms"] < next_t and r is not rows[-1]:
            continue
        next_t = r["t_ms"] + 100
        g = math.sqrt(r["gx"] ** 2 + r["gy"] ** 2 + r["gz"] ** 2)
        a = math.sqrt(r["ax"] ** 2 + r["ay"] ** 2 + r["az"] ** 2)
        print(f"{r['t_ms']:6d} {g:9.3f} {a:8.2f} {pitch_deg(r):6.1f}  {STABILITY.get(r['stability'], r['stability']):10} "
              f"{STATE.get(r['state'], r['state'])}")
    if csv_dir:
        os.makedirs(csv_dir, exist_ok=True)
        path = os.path.join(csv_dir, f"wake_trace_{msg.get('cycle')}_{rows[0]['t_ms']}.csv")
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(",".join(FIELDS) + "\n")
            for r in rows:
                f.write(",".join(str(r[k]) for k in FIELDS) + "\n")
        print(f"Saved {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", required=True, help="MQTT broker host")
    ap.add_argument("--device-id", default="magic_wand_001")
    ap.add_argument("--watch", type=int, metavar="N", help="wait for the next N traces instead of the latest")
    ap.add_argument("--csv-dir", help="also save every reading of each trace to a CSV in this folder")
    args = ap.parse_args()

    topic = f"wand/{args.device_id}/wake_trace"
    m = Mqtt(args.broker, client_id=f"wake-trace-{os.getpid()}")
    m.subscribe(topic)
    _, payload = m.next_message(3)  # The retained (latest) trace, if any
    if not args.watch:
        if not payload:
            print("No wake trace on the broker yet (needs a pickup after a deep sleep, development build).")
            return 1
        show(json.loads(payload), args.csv_dir)
        return 0
    last = json.loads(payload).get("cycle") if payload else None
    seen = 0
    print(f"Waiting for {args.watch} pickups (leave the wand on the table until it sleeps, then pick it up).",
          flush=True)
    while seen < args.watch:
        t, payload = m.next_message(3600)
        if t != topic or not payload:
            continue
        msg = json.loads(payload)
        if msg.get("cycle") == last:
            continue
        last = msg.get("cycle")
        show(msg, args.csv_dir)
        seen += 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
