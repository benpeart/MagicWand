"""Coached session for tuning the spell detector: tells you what to do, records everything.

It asks the wand (MQTT "raw_stream", development builds) to stream every IMU
reading with its detector state, then prompts you through trials, with a beep at
each step: put the wand down, pick it up, hold still, cast a spell, put it down,
and trials with no spell (pick up and put down, hold still, walk around). Each
step's timing is saved with the readings to data/tuning/session_<time>.json.
tools/tune_detection.py then replays the sessions to find detector settings that
catch the spells and ignore everything else.

Run it with the wand on battery (as in normal use) and the capture server
(data/wifi_capture_gestures.py) not running: this script takes its port. The
stream and the spells the wand detects both arrive there, told apart by their
first line.

Usage:  python tools/coach_detection.py --broker 192.168.2.145
        python tools/coach_detection.py --broker 192.168.2.145 --rounds 1 --spells lumos nox
"""
import argparse
import base64
import json
import os
import random
import socket
import sys
import threading
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boot_timing import Mqtt  # noqa: E402

SPELLS = ["lumos", "nox", "avada_kedavra", "arresto_momentum", "aparecium",
          "expecto_patronum", "wingardium_leviosa", "expelliarmus"]
RECORD_SIZE = 64

# (kind, prompt, seconds). kind is what the readings in that step should be:
# only "cast" steps should produce a spell.
TABLE = ("table", "Leave the wand ON THE TABLE", 3)
PICKUP = ("pickup", "PICK UP the wand and hold it ready to cast", 3)
PUTDOWN = ("putdown", "PUT the wand DOWN on the table", 3)


def hold(seconds):
    return ("hold", "HOLD STILL, ready to cast", seconds)


def cast(spell):
    return ("cast", f"CAST {spell.upper().replace('_', ' ')}, then hold still", 5, spell)


def build_protocol(spells, rounds, seed):
    rng = random.Random(seed)
    trials = []
    for _ in range(rounds):
        round_trials = [("spell", [TABLE, PICKUP, hold(2), cast(s), hold(2), PUTDOWN]) for s in spells]
        round_trials += [("no spell", [TABLE, PICKUP, hold(6), PUTDOWN])] * 2
        round_trials += [("walk", [TABLE, PICKUP, ("walk", "WALK AROUND holding the wand, no spells", 10), PUTDOWN])]
        a, b = rng.sample(spells, 2) if len(spells) > 1 else (spells[0], spells[0])
        round_trials += [("back to back", [TABLE, PICKUP, hold(2), cast(a), hold(1.5), cast(b), hold(2), PUTDOWN])]
        rng.shuffle(round_trials)
        trials += round_trials
    return trials


def beep(freq=880, ms=150):
    try:
        import winsound
        winsound.Beep(freq, ms)
    except (ImportError, RuntimeError):
        print("\a", end="", flush=True)


class Recorder:
    """Accepts the wand's stream and its spell captures, both on the capture port."""

    def __init__(self, port):
        self.lock = threading.Lock()
        self.header = None
        self.data = bytearray()
        self.clock_offset = None  # min(PC time - wand time) over arrivals, s
        self.captures = []
        self.connected = threading.Event()
        self.stop = False
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", port))
        srv.listen(4)
        srv.settimeout(0.5)
        threading.Thread(target=self._accept, args=(srv,), daemon=True).start()

    def _accept(self, srv):
        while not self.stop:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        """The first line says what it is: the stream's header, or a whole spell capture."""
        conn.settimeout(10)
        buf = b""
        try:
            while b"\n" not in buf:
                chunk = conn.recv(65536)
                if not chunk:
                    break
                buf += chunk
            line, _, rest = buf.partition(b"\n")
            first = json.loads(line)
        except (OSError, ValueError):
            conn.close()
            return
        if "record_size" in first:
            self._stream(conn, first, rest)
        else:
            with self.lock:
                self.captures.append({"t_pc": time.time(), "status": first.get("status"),
                                      "duration_ms": first.get("duration_ms"),
                                      "total_arc_rad": first.get("total_arc_rad")})
            conn.close()

    def _stream(self, conn, header, buf):
        conn.settimeout(5)
        try:
            if header.get("record_size") != RECORD_SIZE:
                print(f"\nERROR: stream record size {header.get('record_size')}, expected {RECORD_SIZE}")
                return
            with self.lock:
                self.header = header
            self.connected.set()
            pending = buf
            while not self.stop:
                chunk = conn.recv(65536)
                if not chunk:
                    break
                arrived = time.time()
                pending += chunk
                n = len(pending) // RECORD_SIZE * RECORD_SIZE
                if n:
                    last_now = int.from_bytes(pending[n - RECORD_SIZE + 8:n - RECORD_SIZE + 16], "little", signed=True)
                    off = arrived - last_now / 1e6
                    with self.lock:
                        self.data += pending[:n]
                        if self.clock_offset is None or off < self.clock_offset:
                            self.clock_offset = off
                    pending = pending[n:]
        except (OSError, ValueError) as exc:
            print(f"\nStream ended: {exc}")
        finally:
            conn.close()
            self.connected.clear()

    def readings(self):
        with self.lock:
            return len(self.data) // RECORD_SIZE


def run_step(step, rec):
    kind, prompt, secs = step[:3]
    beep(1200 if kind == "cast" else 880)
    t0 = time.time()
    end = t0 + secs
    while True:
        left = end - time.time()
        if left <= 0:
            break
        status = "" if rec.connected.is_set() else "   (STREAM LOST)"
        print(f"\r  >> {prompt:<55} {left:4.1f} s{status}   ", end="", flush=True)
        time.sleep(0.1)
    print()
    phase = {"kind": kind, "prompt": prompt, "t_start": t0, "t_end": time.time()}
    if len(step) > 3:
        phase["spell"] = step[3]
    return phase


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", required=True, help="MQTT broker host")
    ap.add_argument("--device-id", default="magic_wand_001")
    ap.add_argument("--port", type=int, default=5000, help="capture server port (the stream uses port + 1)")
    ap.add_argument("--rounds", type=int, default=2, help="rounds of trials (default 2, about 4 min each)")
    ap.add_argument("--spells", nargs="+", default=SPELLS, help="spells to cast (default: all 8)")
    ap.add_argument("--out", default=os.path.join("data", "tuning"), help="folder for session files")
    ap.add_argument("--seed", type=int, default=None, help="trial order seed")
    args = ap.parse_args()

    rec = Recorder(args.port)
    mqtt = Mqtt(args.broker, client_id=f"coach-{int(time.time())}")
    cmd = f"wand/{args.device_id}/cmd"
    trials = build_protocol(args.spells, args.rounds, args.seed)
    total_s = sum(step[2] for _, steps in trials for step in steps)
    stream_s = int(total_s + 600)

    print(f"{len(trials)} trials, about {total_s / 60:.0f} minutes. Follow the prompts; a beep marks each "
          "new step (a higher beep: cast now).\nIf the wand is asleep, pick it up to wake it.")
    mqtt.publish(cmd, f"raw_stream {stream_s}")
    while not rec.connected.wait(1):
        mqtt.next_message(0.1)  # keep the MQTT connection alive
        print("\r  Waiting for the wand's stream (pick the wand up to wake it)...", end="", flush=True)
    print("\n  Stream connected. Put the wand on the table; starting in 5 s.")
    time.sleep(5)

    phases = []
    try:
        for n, (name, steps) in enumerate(trials, 1):
            print(f"\nTrial {n}/{len(trials)}: {name}")
            for step in steps:
                phases.append(run_step(step, rec))
            mqtt.next_message(0.05)
    except KeyboardInterrupt:
        print("\nStopped early; saving what was recorded.")
    beep(660, 400)
    time.sleep(1.5)  # the last readings in flight
    mqtt.publish(cmd, "raw_stream 0")
    rec.stop = True

    with rec.lock:
        data, header, offset, captures = bytes(rec.data), rec.header, rec.clock_offset, list(rec.captures)
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, f"session_{datetime.now():%Y%m%d-%H%M%S}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"format": 1, "header": header, "clock_offset_s": offset, "phases": phases,
                   "captures": captures, "spells": args.spells, "records_b64": base64.b64encode(data).decode()}, f)
    readings = len(data) // RECORD_SIZE
    print(f"\nSaved {readings} readings ({readings / 100:.0f} s), {len(phases)} steps and "
          f"{len(captures)} wand captures to {path}")
    print(f"Next: python tools/tune_detection.py {path}")


if __name__ == "__main__":
    main()
