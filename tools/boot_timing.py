"""Measures the wand's wake time over many deep-sleep cycles, without moving it.

Each cycle sends "sleep_test <s> [quiet] [motion]" to wand/<id>/cmd. The wand goes into
its normal wake-on-motion deep sleep, wakes on a timer, and publishes its boot
milestones to wand/<id>/boot_profile (main/boot_profile.h). This prints each
cycle and then the median and worst case of every milestone, in ms from the
moment the chip woke.

Needs a development build (CONFIG_WAND_SLEEP_TEST=y). The wand can stay on USB
power; use --quiet to time boots without logging, as on battery, and
--motion to leave wake-on-motion armed: a wake before the timer is a false wake.

--watch N sends nothing: it waits for N real wake-on-motion boots (pick the
wand up after it has slept, on battery) and reports those. A motion wake has
no timer to say when the chip woke, so the time before app_main is taken as
--boot-offset (measured on sleep-test wakes: wake_to_app - app_main).

Usage:  python tools/boot_timing.py --broker 192.168.2.145 --cycles 20
        python tools/boot_timing.py --broker 192.168.2.145 --cycles 20 --quiet --csv out.csv
        python tools/boot_timing.py --broker 192.168.2.145 --cycles 10 --motion
        python tools/boot_timing.py --broker 192.168.2.145 --watch 10
No packages needed: a minimal MQTT 3.1.1 client is included.
"""
import argparse
import json
import socket
import statistics
import struct
import sys
import time

MILESTONES = ["app_main", "imu_init", "imu_up", "reports_on", "first_report",
              "quat_valid", "armable", "stab_first", "off_table", "aimed", "gyro_still", "accel_still",
              "armed", "wifi_up", "mqtt_up"]


class Mqtt:
    """Just enough MQTT 3.1.1: connect, subscribe, publish (QoS 0), read publishes."""

    def __init__(self, host, port=1883, client_id="boot-timing"):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.buf = b""
        self._send(0x10, self._s(b"MQTT") + b"\x04\x02" + struct.pack(">H", 60) + self._s(client_id.encode()))
        kind, body = self._read_packet(5)
        if kind != 0x20 or body[1] != 0:
            raise RuntimeError("MQTT connect refused")
        self.last_ping = time.time()

    @staticmethod
    def _s(b):
        return struct.pack(">H", len(b)) + b

    def _send(self, header, body):
        n, enc = len(body), b""
        while True:
            byte, n = n % 128, n // 128
            enc += bytes([byte | (0x80 if n else 0)])
            if not n:
                break
        self.sock.sendall(bytes([header]) + enc + body)

    def _read_packet(self, timeout):
        end = time.time() + timeout
        while True:
            pkt = self._parse()
            if pkt:
                return pkt
            left = end - time.time()
            if left <= 0:
                return None, None
            self.sock.settimeout(left)
            try:
                data = self.sock.recv(65536)
            except socket.timeout:
                return None, None
            if not data:
                raise RuntimeError("MQTT connection closed")
            self.buf += data

    def _parse(self):
        if len(self.buf) < 2:
            return None
        mult, length, i = 1, 0, 1
        while True:
            if i >= len(self.buf):
                return None
            byte = self.buf[i]
            length += (byte & 0x7F) * mult
            mult *= 128
            i += 1
            if not byte & 0x80:
                break
        if len(self.buf) < i + length:
            return None
        kind, body = self.buf[0] & 0xF0, self.buf[i:i + length]
        self.buf = self.buf[i + length:]
        return kind, body

    def subscribe(self, topic):
        self._send(0x82, b"\x00\x01" + self._s(topic.encode()) + b"\x00")

    def publish(self, topic, payload, qos=1):
        # QoS 1 so a command sent while the wand is reconnecting is queued for it
        body = self._s(topic.encode()) + (b"\x00\x02" if qos else b"") + payload.encode()
        self._send(0x30 | (qos << 1), body)

    def next_message(self, timeout):
        """Returns (topic, payload) of the next PUBLISH, or (None, None) on timeout."""
        end = time.time() + timeout
        while time.time() < end:
            if time.time() - self.last_ping > 30:
                self._send(0xC0, b"")
                self.last_ping = time.time()
            kind, body = self._read_packet(min(5, max(0.1, end - time.time())))
            if kind == 0x30:
                tlen = struct.unpack(">H", body[:2])[0]
                return body[2:2 + tlen].decode(), body[2 + tlen:].decode(errors="replace")
            if kind is not None and kind & 0xF0 == 0x30:  # QoS 1 publish: skip packet id
                tlen = struct.unpack(">H", body[:2])[0]
                return body[2:2 + tlen].decode(), body[4 + tlen:].decode(errors="replace")
        return None, None


def relative(record, boot_offset=None):
    """Milestones in ms from the moment the chip woke (wake_to_app before app_main)."""
    base = record.get("wake_to_app")
    app = record.get("app_main")
    if base is None and boot_offset is not None and app is not None:
        base = app + boot_offset
    out = {}
    for key in MILESTONES:
        v = record.get(key)
        if v is None or app is None:
            out[key] = None
        elif base is None:
            out[key] = v  # ms since the chip started (esp_timer)
        else:
            out[key] = base + (v - app)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", required=True, help="MQTT broker host")
    ap.add_argument("--device-id", default="magic_wand_001")
    ap.add_argument("--cycles", type=int, default=10)
    ap.add_argument("--sleep", type=int, default=3, help="seconds asleep per cycle (default 3)")
    ap.add_argument("--quiet", action="store_true", help="no logging on the measured boots")
    ap.add_argument("--motion", action="store_true",
                    help="motion can wake the wand too, as in a real sleep: reports false (early) wakes")
    ap.add_argument("--timeout", type=float, default=60, help="seconds to wait for each boot record")
    ap.add_argument("--csv", help="also write every cycle to this CSV file")
    ap.add_argument("--watch", type=int, metavar="N",
                    help="send nothing; report the next N real wake-on-motion boots")
    ap.add_argument("--boot-offset", type=float, default=26.0,
                    help="ms from wake to esp_timer start, for --watch (default 26)")
    args = ap.parse_args()

    base = f"wand/{args.device_id}"
    m = Mqtt(args.broker, client_id=f"boot-timing-{int(time.time())}")
    m.subscribe(f"{base}/boot_profile")

    # The retained record of the previous boot arrives first: note its cycle.
    _, payload = m.next_message(3)
    last_cycle = json.loads(payload).get("cycle") if payload else None

    rows = []
    if args.watch:
        print(f"Waiting for {args.watch} wake-on-motion boots. Leave the wand still on the table "
              "until it sleeps (45 s), then pick it up and hold it still until it arms.", flush=True)
        while len(rows) < args.watch:
            topic, payload = m.next_message(3600)
            if topic != f"{base}/boot_profile" or not payload:
                continue
            r = json.loads(payload)
            if r.get("cycle") == last_cycle:
                continue
            last_cycle = r.get("cycle")
            if r.get("cause") != "motion":
                print(f"  (boot cause '{r.get('cause')}', not counted)", flush=True)
                continue
            rel = relative(r, args.boot_offset)
            rows.append((r, rel))
            imu_ms = (r["imu_up"] - r["imu_init"]) if r.get("imu_up") and r.get("imu_init") else None
            imu = "?" if imu_ms is None else f"{imu_ms:.0f} ms ({'resumed' if imu_ms < 50 else 'RESET'})"
            shown = "  ".join(f"{k}={rel[k]:.0f}" for k in ("first_report", "stab_first", "off_table", "aimed", "gyro_still", "accel_still",
                                                    "armed", "wifi_up", "mqtt_up")
                              if rel.get(k) is not None)
            first = f"  first class {r['first_class']}" if r.get("first_class") else ""
            print(f"wake {len(rows):3d}: slept {r.get('slept_s', 0):.0f} s  IMU start {imu}{first}  {shown}", flush=True)
    else:
        cmd = f"sleep_test {args.sleep}" + (" quiet" if args.quiet else "") + (" motion" if args.motion else "")
        early = 0
        for n in range(1, args.cycles + 1):
            m.publish(f"{base}/cmd", cmd)
            sent = time.time()
            record = None
            while time.time() - sent < args.timeout:
                topic, payload = m.next_message(args.timeout - (time.time() - sent))
                if topic != f"{base}/boot_profile" or not payload:
                    continue
                r = json.loads(payload)
                if r.get("cycle") != last_cycle and r.get("cause") in ("sleep_test", "motion"):
                    record = r
                    break
            if record is None:
                print(f"cycle {n}: no boot record within {args.timeout:.0f} s; stopping")
                break
            last_cycle = record.get("cycle")
            if record.get("cause") == "motion":
                early += 1
                print(f"cycle {n:3d}: WOKE EARLY by motion after {record.get('slept_s', 0):.1f} s "
                      f"(timer {args.sleep} s)", flush=True)
                time.sleep(1.0)
                continue
            rel = relative(record)
            rows.append((record, rel))
            shown = "  ".join(f"{k}={rel[k]:.0f}" for k in ("app_main", "imu_up", "first_report", "armable", "wifi_up", "mqtt_up")
                              if rel.get(k) is not None)
            print(f"cycle {n:3d}: {shown}", flush=True)
            time.sleep(1.0)  # let the wand finish publishing before the next sleep

    if not args.watch and args.motion:
        print(f"\n{early} of {len(rows) + early} sleeps woke early by motion")
    if not rows:
        return 1

    what = (f"motion wakes, ms from wake (app_main = esp_timer + {args.boot_offset:.0f} ms)" if args.watch
            else f"cycles, ms from wake{' (quiet)' if args.quiet else ''}")
    print(f"\n{len(rows)} {what}:")
    print(f"{'milestone':14s} {'median':>8s} {'min':>8s} {'max':>8s}")
    for key in ["wake_to_app"] + MILESTONES:
        vals = [r.get(key) for r, _ in rows] if key == "wake_to_app" else [rel[key] for _, rel in rows]
        vals = [v for v in vals if v is not None]
        if vals:
            print(f"{key:14s} {statistics.median(vals):8.1f} {min(vals):8.1f} {max(vals):8.1f}")

    if args.csv:
        with open(args.csv, "w", encoding="utf-8") as f:
            cols = ["cycle", "quiet", "slept_s", "wake_to_app"] + MILESTONES
            f.write(",".join(cols) + "\n")
            for record, rel in rows:
                vals = [record.get("cycle"), record.get("quiet"), record.get("slept_s"), record.get("wake_to_app")]
                vals += [rel[k] for k in MILESTONES]
                f.write(",".join("" if v is None else str(v) for v in vals) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
