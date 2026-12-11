"""Tunes the spell detector on coached sessions (tools/coach_detection.py).

For each session it first replays the readings through tools/detector.py with
the firmware's own settings and checks the result against the states the wand
recorded (the Python copy must match the firmware). Then it reports, for those
settings and the best ones found by a grid search:
  - spells caught: a "cast" step with a spell the normalizer accepts, started in
    that step (or in the first second of the hold after it);
  - false spells: an accepted spell started in any other step (table, pick up,
    hold still, put down, walk), listed by step;
  - the motion energy of each kind of step, so thresholds can be read off.
A spell the wand's normalizer rejects (too little tip movement) is not counted
as false: it never reaches the recognizer. That check needs the PC normalizer
(build-host, test/run_host_tests.ps1); without it every detected spell counts.

Usage:  python tools/tune_detection.py data/tuning/session_*.json
        python tools/tune_detection.py data/tuning/*.json --set start=1.5 min_peak=3
"""
import argparse
import glob
import itertools
import sys

import numpy as np

import detector as D

GRACE_US = 1_000_000  # a spell may start up to 1 s into the hold after its cast step
FP_WEIGHT = 3.0       # a false spell costs this many missed ones


def prepare(paths):
    sessions = []
    for pattern in paths:
        for path in sorted(glob.glob(pattern)) or [pattern]:
            sess = D.load_session(path)
            rec = sess["records"]
            if len(rec) < 100 or sess.get("clock_offset_s") is None:
                print(f"{path}: too few readings, skipped")
                continue
            s0 = D.settings_from_header(sess["header"] or {})
            match, err = D.check_parity(rec, s0)
            gaps = int(np.sum((np.diff(rec["seq"].astype(int)) % 256) - 1))
            print(f"{path}: {len(rec) / 100:.0f} s, states match the wand {match * 100:.2f} % "
                  f"(energy error {err:.1e}), {gaps} lost readings")
            sess.update(path=path, s0=s0, raw=D.raw_energy(rec, s0), pitch=D.pitch_deg(rec),
                        phases=D.phases_in_wand_time(sess))
            sessions.append(sess)
    return sessions


def phase_at(phases, t):
    for k, p in enumerate(phases):
        if p["a_us"] <= t < p["b_us"]:
            return k
    return None


def evaluate(sessions, s, detail=False):
    casts = hits = extras = 0
    fps = {}
    fp_list, miss_list = [], []
    for si, sess in enumerate(sessions):
        rec, phases = sess["records"], sess["phases"]
        energy = D.ema(sess["raw"], s["alpha"], float(rec["energy"][0]))
        dets = D.run(rec, s, energy=energy, pitch=sess["pitch"])
        per_cast = {k: 0 for k, p in enumerate(phases) if p["kind"] == "cast"}
        for d in dets:
            if d.kind != "spell":
                continue
            ok = D.normalizer_accepts(rec, d, key=si)
            if ok is False:
                continue
            t = int(rec["now_us"][d.trigger])
            k = phase_at(phases, t)
            if k is None:
                continue
            if phases[k]["kind"] != "cast" and k > 0 and phases[k - 1]["kind"] == "cast" \
                    and t - phases[k]["a_us"] < GRACE_US:
                k -= 1
            if phases[k]["kind"] == "cast":
                per_cast[k] += 1
            else:
                kind = phases[k]["kind"]
                fps[kind] = fps.get(kind, 0) + 1
                if detail:
                    dur = (rec["now_us"][d.end] - rec["now_us"][d.trigger]) / 1000
                    fp_list.append(f"{kind:8s} at {(t - phases[0]['a_us']) / 1e6:6.1f} s: peak energy "
                                   f"{d.peak:.2f}, {dur:.0f} ms, pitch {sess['pitch'][d.trigger]:.0f} deg")
        for k, n in per_cast.items():
            casts += 1
            hits += n > 0
            extras += max(0, n - 1)
            if n == 0 and detail:
                a, b = phases[k]["a_us"], phases[k]["b_us"]
                m = (rec["now_us"] >= a) & (rec["now_us"] < b)
                peak = float(energy[m].max()) if m.any() else 0
                st = D.STATE_NAMES[int(rec["state"][np.argmax(m)])] if m.any() else "?"
                miss_list.append(f"{phases[k].get('spell', '?'):18s} at {(a - phases[0]['a_us']) / 1e6:6.1f} s: "
                                 f"peak energy {peak:.2f}, wand was {st}")
    nfp = sum(fps.values())
    score = hits - FP_WEIGHT * nfp - 0.5 * extras
    return {"score": score, "casts": casts, "hits": hits, "extras": extras, "fp": nfp, "fps": fps,
            "fp_list": fp_list, "miss_list": miss_list}


def show(title, s, r):
    fps = ", ".join(f"{k} {v}" for k, v in sorted(r["fps"].items())) or "none"
    print(f"\n{title}: {D.fmt_settings(s)}")
    print(f"  spells caught {r['hits']}/{r['casts']}, false spells {r['fp']} ({fps}), "
          f"extra detections in a cast {r['extras']}")
    for line in r["fp_list"]:
        print(f"    false: {line}")
    for line in r["miss_list"]:
        print(f"    missed: {line}")


def energy_report(sessions):
    """Smoothed motion energy by kind of step: the peak in each step."""
    by_kind = {}
    for sess in sessions:
        rec = sess["records"]
        energy = D.ema(sess["raw"], sess["s0"]["alpha"], float(rec["energy"][0]))
        for p in sess["phases"]:
            m = (rec["now_us"] >= p["a_us"]) & (rec["now_us"] < p["b_us"])
            if m.any():
                by_kind.setdefault(p["kind"], []).append(float(energy[m].max()))
    print("\nPeak smoothed motion energy per step (min / median / 90th pct / max):")
    for kind, v in sorted(by_kind.items()):
        v = np.asarray(v)
        print(f"  {kind:8s} n={len(v):3d}  {v.min():5.2f} / {np.median(v):5.2f} / "
              f"{np.percentile(v, 90):5.2f} / {v.max():5.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("sessions", nargs="+", help="session files (wildcards allowed)")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE",
                    help="evaluate these settings instead of searching (e.g. start=1.5 min_peak=3)")
    ap.add_argument("--top", type=int, default=8, help="how many of the best settings to list")
    args = ap.parse_args()

    sessions = prepare(args.sessions)
    if not sessions:
        sys.exit("No usable sessions.")
    s0 = dict(sessions[0]["s0"])
    energy_report(sessions)
    show("Firmware settings", s0, evaluate(sessions, s0, detail=True))

    if args.set:
        s = dict(s0)
        for kv in args.set:
            k, v = kv.split("=", 1)
            if k not in s:
                sys.exit(f"Unknown setting {k}; known: {', '.join(s)}")
            s[k] = float(v)
        show("Requested settings", s, evaluate(sessions, s, detail=True))
        return

    grid = {"start": [1.0, 1.25, 1.5, 1.75, 2.0, 2.5], "stop": [0.35, 0.45, 0.55, 0.65],
            "still_ms": [250, 300, 350], "min_ms": [200, 300, 400], "min_peak": [0, 2.0, 3.0, 4.0]}
    results = []
    combos = list(itertools.product(*grid.values()))
    for n, values in enumerate(combos, 1):
        s = dict(s0, **dict(zip(grid, values)))
        if s["stop"] >= s["start"] or (s["min_peak"] and s["min_peak"] <= s["start"]):
            continue
        r = evaluate(sessions, s)
        # Ties: prefer settings closest to the firmware's (smallest change).
        change = sum(abs(s[k] - s0[k]) / max(abs(s0[k]), 1) for k in grid)
        results.append((-r["score"], change, n, s, r))
        print(f"\r  searching {n}/{len(combos)}", end="", flush=True)
    print()
    results.sort(key=lambda x: x[:3])
    for rank, (_, _, _, s, r) in enumerate(results[:args.top], 1):
        fps = ", ".join(f"{k} {v}" for k, v in sorted(r["fps"].items())) or "none"
        print(f"  #{rank}: caught {r['hits']}/{r['casts']}, false {r['fp']} ({fps}), extra {r['extras']}  "
              f"| {D.fmt_settings(s)}")
    best = results[0][3]
    show("Best settings", best, evaluate(sessions, best, detail=True))
    print("\nA small session can make several settings look equally good: record more sessions "
          "(different days, standing and sitting) before changing the firmware.")


if __name__ == "__main__":
    main()
