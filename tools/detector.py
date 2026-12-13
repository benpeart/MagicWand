"""The wand's spell detector (main/gesture_task.cpp) in Python, for tuning.

Replays a raw IMU stream (main/raw_stream.h, recorded with each session by the
data-collection server, collector/) through the same state machine as the
firmware, with any settings, and reports what it would have detected.
check_parity() compares a replay with the firmware settings against the states
the wand itself recorded, which shows this copy still matches the firmware.
tools/tune_detection.py uses it; tools/tune_detection.md explains both.

Keep in step with gesture_task.cpp: SETTLING (just picked up) arms to IDLE after
STILL_MS of energy below the stop threshold off the table, held within the
ready pitch limits; IDLE starts a spell (ACTIVE) when energy rises above the
start threshold and the wand was aimed within the pitch limits where the motion
began (its last still reading); ACTIVE ends after STILL_MS still, relative to
the spell's peak energy (STOP_REL) (a spell, or
"too short" if the motion lasted under MIN_GESTURE_MS) and re-arms at once if
the wand is within the ready limits, or waits in COOLDOWN until it is held
still within them; at MAX_GESTURE_MS it goes to COMPLETING, then COOLDOWN.
Picking the wand up off the table restarts SETTLING. The ready limits and the
aim check at the motion's start are the positioning-move rules
(docs/spell_detection_design.md §7); sessions recorded before them replay
with both off. Not modelled: the pause while a spell's effect plays (IDLE ->
COOLDOWN), which only recognize builds have; sessions are recorded with
capture builds. Nor the seconds after a wake by motion, when the firmware
judges motion by rotation alone until the linear acceleration has settled
(a streaming wand doesn't sleep).

Run on its own, it checks that parity for each session folder given:
    python tools/detector.py data/sessions/*/*
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "training"))

SETTLING, IDLE, ACTIVE, COMPLETING, COOLDOWN = range(5)
STATE_NAMES = ["settling", "idle", "active", "completing", "cooldown"]
ON_TABLE = 1
IN_HAND = (2, 3, 4)  # STATIONARY, STABLE, MOTION: arming needs one (not ON_TABLE, nor unclassified yet)
PRE_TRIGGER_SAMPLES = 21
POST_PADDING_SAMPLES = 16
RING_CAPACITY = 448
SAMPLE_US = 10000  # 100 Hz

RECORD = np.dtype([("t_us", "<i8"), ("now_us", "<i8"),
                   ("ax", "<f4"), ("ay", "<f4"), ("az", "<f4"), ("gx", "<f4"), ("gy", "<f4"), ("gz", "<f4"),
                   ("qw", "<f4"), ("qx", "<f4"), ("qy", "<f4"), ("qz", "<f4"), ("energy", "<f4"),
                   ("accuracy", "u1"), ("stability", "u1"), ("seq", "u1"), ("state", "u1")])
assert RECORD.itemsize == 64

# Firmware values (gesture_task.cpp, gesture_normalize.h, data_types.h).
FIRMWARE = {
    "start": 1.0, "stop": 0.45, "alpha": 0.25, "still_ms": 180, "min_ms": 200, "max_ms": 3000,
    "post_padding_ms": 150, "pitch_min": -45.0, "pitch_max": 65.0, "accel_ref": 2.0, "gyro_ref": 1.5,
    # Positioning-move rules: arm only when held still within the ready pitch
    # limits, and check the aim where the motion began (1) or mid-swing (0).
    "ready_min": -45.0, "ready_max": 65.0, "aim_at_onset": 1,
    # A spell ends when the energy stays below this fraction of its peak (or the
    # stop threshold, if higher) for still_ms.
    "stop_rel": 0.15,
    # Candidate rule (off in the firmware): arming judges stillness by rotation
    # alone, not the whole energy. Arms sooner after a pickup; costs false spells.
    "arm_gyro": 0,
    # Candidate rule (off in the firmware): a spell must reach this smoothed energy.
    "min_peak": 0.0,
}
# What the rules' settings were before the firmware had them (both off).
RULES_OFF = {"ready_min": -90.0, "ready_max": 90.0, "aim_at_onset": 0}


def settings_from_header(header):
    """FIRMWARE overlaid with the settings the stream header reports."""
    s = dict(FIRMWARE)
    h = header.get("settings", {})
    for ours, theirs in (("start", "moving_start_thresh"), ("stop", "moving_stop_thresh"),
                         ("alpha", "smooth_alpha"), ("still_ms", "still_ms"), ("min_ms", "min_gesture_ms"),
                         ("max_ms", "max_gesture_ms"), ("post_padding_ms", "post_padding_ms"),
                         ("pitch_min", "aim_pitch_min_deg"), ("pitch_max", "aim_pitch_max_deg"),
                         ("accel_ref", "motion_accel_ref_mps2"), ("gyro_ref", "motion_gyro_ref_radps"),
                         ("ready_min", "ready_pitch_min_deg"), ("ready_max", "ready_pitch_max_deg"),
                         ("aim_at_onset", "aim_at_onset"), ("stop_rel", "stop_rel")):
        if theirs in h:
            s[ours] = h[theirs]
    if h and "aim_at_onset" not in h:  # Recorded before the positioning-move rules
        s.update(RULES_OFF)
    if h and "stop_rel" not in h:  # Recorded before the relative end of a spell (2.4.1)
        s["stop_rel"] = 0.0
    return s


def load_session(folder):
    """A data-collection session folder (docs/data_collection.md §9): its stream
    records, the wand's hello (settings), its events, and the offset between
    server time (s) and wand time (us), from when stream batches arrived."""
    folder = Path(folder)
    with open(folder / "session.json", encoding="utf-8") as f:
        meta = json.load(f)
    records = np.fromfile(folder / "stream.bin", dtype=RECORD)
    events_path = folder / "events.jsonl"
    if not events_path.exists():  # A copy may keep it next to the folder
        events_path = folder.parent / f"{folder.name}.events.jsonl"
    with open(events_path, encoding="utf-8") as f:
        events = [json.loads(line) for line in f if line.strip()]
    pairs = []  # (server time s, wand time us)
    index = folder / "stream_index.jsonl"
    if index.exists():
        with open(index, encoding="utf-8") as f:
            pairs = [(r["t"], r["wand_now_us"]) for r in map(json.loads, f) if r.get("wand_now_us")]
    if not pairs:  # Older copies: the detector state changes the server logged
        pairs = [(e["t"], e["wand_now_us"]) for e in events if e["type"] == "wand_state" and e.get("wand_now_us")]
    # A wand that restarted mid-session starts its clock again: keep the part before.
    back = np.flatnonzero(np.diff(records["now_us"].astype(np.int64)) < 0)
    if len(back):
        print(f"{folder}: the wand restarted during the session; using the first {(back[0] + 1) / 100:.0f} s")
        records = records[:back[0] + 1]
        cut = next((i for i in range(1, len(pairs)) if pairs[i][1] < pairs[i - 1][1]), len(pairs))
        pairs = pairs[:cut]
    # Arrival is always after the reading: the smallest lag is the closest to the true offset.
    offset = float(np.percentile([t - us / 1e6 for t, us in pairs], 5)) if pairs else None
    return {"path": str(folder), "meta": meta, "header": meta.get("wand_hello") or {}, "records": records,
            "events": events, "clock_offset_s": offset}


def raw_energy(rec, s):
    a = np.sqrt(rec["ax"].astype(np.float64) ** 2 + rec["ay"] ** 2 + rec["az"] ** 2)
    g = np.sqrt(rec["gx"].astype(np.float64) ** 2 + rec["gy"] ** 2 + rec["gz"] ** 2)
    return a / s["accel_ref"] + g / s["gyro_ref"]


def pitch_deg(rec, shaft=(-1.0, 0.0, 0.0)):
    """Shaft pitch above horizontal (compute_wand_pitch_deg)."""
    w, x, y, z = (rec[k].astype(np.float64) for k in ("qw", "qx", "qy", "qz"))
    n = np.sqrt(w * w + x * x + y * y + z * z)
    n[n == 0] = 1
    w, x, y, z = w / n, x / n, y / n, z / n
    vx, vy, vz = shaft
    # z component of q * v * q^-1
    uz = 2 * (x * z - w * y) * vx + 2 * (y * z + w * x) * vy + (1 - 2 * (x * x + y * y)) * vz
    return np.degrees(np.arcsin(np.clip(uz, -1, 1)))


def ema(raw, alpha, first=None):
    """Smoothed energy after each reading. first: the value after reading 0 (the
    wand's recorded one, so a replay picks up where the wand was)."""
    out = np.empty_like(raw)
    e = raw[0] if first is None else first
    out[0] = e
    for i in range(1, len(raw)):
        e = (1 - alpha) * e + alpha * raw[i]
        out[i] = e
    return out


class Detection:
    """cut_off: the motion ran into MAX_GESTURE_MS, so the end may be missing; the
    wand reports it as a failure (red blinks) and the app doesn't use it."""
    __slots__ = ("trigger", "end", "kind", "peak", "cut_off")

    def __init__(self, trigger, end, kind, peak, cut_off=False):
        self.trigger, self.end, self.kind, self.peak, self.cut_off = trigger, end, kind, peak, cut_off

    def __repr__(self):
        return f"Detection({self.kind}{', cut off' if self.cut_off else ''}, {self.trigger}..{self.end}, peak {self.peak:.2f})"


def run(rec, s, energy=None, pitch=None, initial_state=None, states_out=None):
    """Replays the detector over rec with settings s. Returns the Detections:
    kind "spell" (would go to the normalizer), "too_short" or "weak" (below min_peak).
    states_out: optional array filled with the state after each reading."""
    now = rec["now_us"]
    stab = rec["stability"]
    if energy is None:
        energy = ema(raw_energy(rec, s), s["alpha"], float(rec["energy"][0]))
    if pitch is None:
        pitch = pitch_deg(rec)
    arm_gyro = bool(s.get("arm_gyro", 0))
    if arm_gyro:
        g = np.sqrt(rec["gx"].astype(np.float64) ** 2 + rec["gy"] ** 2 + rec["gz"] ** 2) / s["gyro_ref"]
        gyro = ema(g, s["alpha"])
    start, stop, still_us = s["start"], s["stop"], s["still_ms"] * 1000
    min_ms, max_ms, post_us = s["min_ms"], s["max_ms"], s["post_padding_ms"] * 1000
    pmin, pmax, min_peak = s["pitch_min"], s["pitch_max"], s["min_peak"]
    rmin, rmax, at_onset = s["ready_min"], s["ready_max"], bool(s["aim_at_onset"])
    stop_rel = s.get("stop_rel", 0.0)

    state = int(rec["state"][0]) if initial_state is None else initial_state
    last_stab = int(stab[0])
    settle_ts = still_ts = cool_ts = gesture_ts = deadline = 0
    since = trigger = 0
    peak = 0.0
    still_pitch = float(pitch[0])
    out = []
    for i in range(len(rec)):
        t = int(now[i])
        st = int(stab[i])
        if st != last_stab:
            if last_stab == ON_TABLE and st != ON_TABLE:
                state = SETTLING
                settle_ts = 0
            last_stab = st
        e = energy[i]
        above = e > start
        below = e < stop
        p = float(pitch[i])
        ready = rmin <= p <= rmax
        if below:
            still_pitch = p
        if state == SETTLING:
            held = gyro[i] < stop if arm_gyro else below
            if held and ready and st in IN_HAND:
                if settle_ts == 0:
                    settle_ts = t
                elif t - settle_ts >= still_us:
                    state = IDLE
            else:
                settle_ts = 0
        elif state == IDLE:
            aim = still_pitch if at_onset else p
            if st != ON_TABLE and above and pmin <= aim <= pmax:
                state = ACTIVE
                gesture_ts, still_ts, since, trigger, peak = t, 0, 0, i, e
        elif state == ACTIVE:
            since += 1
            peak = max(peak, e)
            if e < max(stop, stop_rel * peak):
                if still_ts == 0:
                    still_ts = t
            else:
                still_ts = 0
            still_done = still_ts != 0 and t - still_ts >= still_us
            time_done = (t - gesture_ts) // 1000 >= max_ms
            buf_done = PRE_TRIGGER_SAMPLES + since + POST_PADDING_SAMPLES >= RING_CAPACITY - 8
            if still_done or time_done or buf_done:
                active_ms = ((still_ts if still_ts else t) - gesture_ts) // 1000
                if active_ms < min_ms:
                    out.append(Detection(trigger, i, "too_short", peak))
                    state = IDLE
                elif still_done:
                    out.append(Detection(trigger, i, "spell" if peak >= min_peak else "weak", peak))
                    state = IDLE if ready else COOLDOWN
                    cool_ts = 0
                else:
                    state = COMPLETING
                    deadline = t + post_us
        elif state == COMPLETING:
            since += 1
            peak = max(peak, e)
            if t >= deadline or PRE_TRIGGER_SAMPLES + since + 1 >= RING_CAPACITY - 2:
                out.append(Detection(trigger, i, "spell" if peak >= min_peak else "weak", peak, cut_off=True))
                state = COOLDOWN
                cool_ts = 0
        elif state == COOLDOWN:
            if below and ready:
                if cool_ts == 0:
                    cool_ts = t
                elif t - cool_ts >= still_us:
                    state = IDLE
            else:
                cool_ts = 0
        if states_out is not None:
            states_out[i] = state
    return out


def check_parity(rec, s):
    """Replays with settings s and compares the state after every reading with
    the one the wand recorded. Returns (fraction matching, smoothed-energy max error)."""
    e = ema(raw_energy(rec, s), s["alpha"], float(rec["energy"][0]))
    states = np.empty(len(rec), dtype=np.uint8)
    run(rec, s, energy=e, states_out=states)
    return float(np.mean(states == rec["state"])), float(np.max(np.abs(e - rec["energy"])))


_norm_cache = {}


def normalizer_accepts(rec, det, key=None):
    """Whether the wand's normalizer accepts the spell (None if the PC library
    isn't built). The normalizer gets PRE_TRIGGER_SAMPLES before the trigger to the end."""
    ck = (key, det.trigger, det.end)
    if ck in _norm_cache:
        return _norm_cache[ck]
    try:
        import wand_capture
        wand_capture.normalizer()
    except Exception:
        return None
    a = max(0, det.trigger - PRE_TRIGGER_SAMPLES)
    seg = rec[a:det.end + 1]
    t0 = int(seg["t_us"][0])
    rows = [[int(r["t_us"]) - t0, r["ax"], r["ay"], r["az"], r["gx"], r["gy"], r["gz"],
             r["qw"], r["qx"], r["qy"], r["qz"], r["accuracy"], r["stability"], r["seq"]] for r in seg]
    cap = {"raw": [[float(v) for v in row] for row in rows], "t0_us": t0, "norm_start": 0,
           "norm_count": len(rows), "onset_idx": det.trigger - a}
    feats, _ = wand_capture.normalize(cap)
    _norm_cache[ck] = feats is not None
    return _norm_cache[ck]


def to_wand_time(sess, t_server):
    """Server time (s) -> wand esp_timer time (us), from the stream's arrival times."""
    return int((t_server - sess["clock_offset_s"]) * 1e6)


def fmt_settings(s, keys=("start", "stop", "still_ms", "min_ms", "min_peak", "pitch_min", "pitch_max",
                          "ready_min", "ready_max", "aim_at_onset")):
    return ", ".join(f"{k}={s[k]:g}" for k in keys)


if __name__ == "__main__":
    import glob
    paths = [p for pattern in sys.argv[1:] for p in sorted(glob.glob(pattern)) or [pattern]]
    paths = [p for p in paths if os.path.isfile(os.path.join(p, "stream.bin"))]
    if not paths:
        sys.exit("No session folders (with stream.bin) found. Copy the sessions from the server first: "
                 "tools/tune_detection.md")
    for path in paths:
        sess = load_session(path)
        s = settings_from_header(sess["header"])
        match, err = check_parity(sess["records"], s)
        print(f"{path}: {len(sess['records'])} readings, states match {match * 100:.2f} %, "
              f"energy max error {err:.2e}")
        if math.isnan(err):
            sys.exit(1)
