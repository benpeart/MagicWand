"""Tunes the spell detector on data-collection sessions (collector/).

Each session folder holds the wand's whole raw stream and the app's timeline:
what the person was asked to do, and when. This tool turns the timeline into
windows with an expected outcome, then replays the stream through
tools/detector.py (first with the firmware's own settings, checking the result
against the states the wand recorded, so the Python copy must match the
firmware), and reports, for those settings and the best ones a grid search
finds:
  - casts caught: a cast window ("Cast!" until the answer) in which a spell
    the normalizer accepts started (pairs need two);
  - false spells: an accepted spell that started while the person was handling
    the wand or holding it still, listed by task;
  - positioning moves: an accepted spell in a cast window that isn't the cast
    the person judged (the move into position, or back), and one between tasks;
  - spells in pointing and non-spell tasks: reported, not scored (the
    recognizer, not the detector, must turn those down);
  - the motion energy of each kind of window, so thresholds can be read off.
A spell the wand's normalizer rejects (too little tip movement) is not counted:
it never reaches the recognizer. That check needs the PC normalizer
(build-host, test/run_host_tests.ps1); without it every detection counts.

Usage:  python tools/tune_detection.py data/sessions/*/*
        python tools/tune_detection.py data/sessions/*/* --search rules
        python tools/tune_detection.py data/sessions/<person>/* --set start=1.5 min_peak=3
Documentation: tools/tune_detection.md
"""
import argparse
import glob
import itertools
import os
import sys

import numpy as np

import detector as D

FP_WEIGHT = 3.0  # A false spell costs this many missed casts
POS_WEIGHT = 1.0  # A positioning move: the recognizer may still turn it down
EXTRA_WEIGHT = 0.5  # A cast caught as two pieces

# The settings each search varies; the rest stay at the sessions' firmware values.
SEARCHES = {
    "thresholds": {"start": [1.0, 1.25, 1.5, 1.75, 2.0, 2.5], "stop": [0.35, 0.45, 0.55, 0.65],
                   "still_ms": [150, 180, 220, 250, 300], "min_ms": [200, 300, 400],
                   "min_peak": [0, 2.0, 3.0, 4.0]},
    "rules": {"aim_at_onset": [0, 1], "pitch_min": [-60, -45, -30], "pitch_max": [45, 55, 65],
              "ready_min": [-90, -45, -30, -15], "ready_max": [30, 45, 55, 65, 90]},
}
SCORED_FALSE = ("handling", "still")  # Windows where any spell is the detector's fault
END_EVENTS = ("judgement", "pc_detection", "step")  # What closes a cast window


def windows(sess):
    """The session's timeline as windows in wand time: kind (cast, handling,
    pointing, nonspell, still), its task, how many spells a cast window
    expects, and the answer the person gave."""
    out, open_w = [], None

    def close(t):
        nonlocal open_w
        if open_w:
            open_w["b_us"] = D.to_wand_time(sess, t)
            out.append(open_w)
            open_w = None

    for e in sess["events"]:
        if open_w and open_w["kind"] == "cast" and e["type"] in END_EVENTS:
            if e["type"] == "judgement":
                open_w["answer"] = e.get("value")
                # The capture(s) the person judged; the window's others were positioning moves.
                judged = [e["capture"]] if e.get("capture") else list(e.get("captures") or [])
                open_w["cast_caps"] = [] if e.get("value") == "positioning" else judged
            close(e["t"])
        if e["type"] != "step":
            continue
        task, phase = e.get("task", ""), e.get("phase")
        if phase == "end":
            close(e["t"])
        elif phase == "cast":
            close(e["t"])
            spells = e.get("spells") or ([task.split(":")[1]] if ":" in task else [task])
            open_w = {"kind": "cast", "task": task, "spells": spells, "expect": len(spells),
                      "a_us": D.to_wand_time(sess, e["t"])}
        elif phase in ("do", "hold"):
            close(e["t"])
            kind = "still" if phase == "hold" else task.split(":")[0]
            open_w = {"kind": kind, "task": task, "a_us": D.to_wand_time(sess, e["t"])}
    if open_w and sess["events"]:
        close(sess["events"][-1]["t"])
    return out


def prepare(paths):
    sessions = []
    for pattern in paths:
        for path in sorted(glob.glob(pattern)) or [pattern]:
            if not os.path.isfile(os.path.join(path, "stream.bin")):
                continue
            sess = D.load_session(path)
            rec = sess["records"]
            if len(rec) < 100 or sess["clock_offset_s"] is None:
                print(f"{path}: too few readings, skipped")
                continue
            s0 = D.settings_from_header(sess["header"])
            match, err = D.check_parity(rec, s0)
            gaps = int(np.sum((np.diff(rec["seq"].astype(int)) % 256) - 1))
            # Each capture's motion, from its trigger to its end, on the readings' clock.
            caps = {e["file"]: (e["t0_us"] + e.get("onset_idx", 0) * D.SAMPLE_US, e["t_end_us"])
                    for e in sess["events"] if e["type"] == "capture" and "t0_us" in e and "t_end_us" in e}
            sess.update(s0=s0, raw=D.raw_energy(rec, s0), pitch=D.pitch_deg(rec), windows=windows(sess),
                        captures=caps)
            casts = sum(w["kind"] == "cast" for w in sess["windows"])
            print(f"{path}: {len(rec) / 100:.0f} s, {casts} casts, states match the wand {match * 100:.2f} % "
                  f"(energy error {err:.1e}), {gaps} lost readings")
            sessions.append(sess)
    return sessions


def window_at(wins, t):
    for k, w in enumerate(wins):
        if w["a_us"] <= t < w["b_us"]:
            return k
    return None


def is_cast(sess, w, a_us, b_us):
    """Whether a detection from a_us to b_us (reading clock) is the cast judged
    in window w, by overlap with the judged capture(s). None if nothing was judged."""
    if "cast_caps" not in w:
        return None
    for name in w["cast_caps"]:
        if name in sess["captures"]:
            on, end = sess["captures"][name]
            if min(b_us, end) > max(a_us, on):
                return True
    return False


def evaluate(sessions, s, detail=False):
    casts = hits = extras = cut = 0
    fps, pos, info = {}, {"cast": 0, "between": 0}, {}
    fp_list, pos_list, miss_list = [], [], []
    for si, sess in enumerate(sessions):
        rec, wins = sess["records"], sess["windows"]
        t0 = int(rec["now_us"][0])
        t_us = rec["t_us"]
        energy = D.ema(sess["raw"], s["alpha"], float(rec["energy"][0]))
        found = {k: 0 for k, w in enumerate(wins) if w["kind"] == "cast"}
        for d in D.run(rec, s, energy=energy, pitch=sess["pitch"]):
            if d.kind != "spell" or D.normalizer_accepts(rec, d, key=si) is False:
                continue
            t = int(rec["now_us"][d.trigger])
            k = window_at(wins, t)
            kind = wins[k]["kind"] if k is not None else "between"
            dur = (rec["now_us"][d.end] - rec["now_us"][d.trigger]) / 1000
            what = (f"{(t - t0) / 1e6:6.1f} s: peak energy {d.peak:.2f}, {dur:.0f} ms, pitch "
                    f"{sess['pitch'][d.trigger]:.0f} -> {sess['pitch'][d.end]:.0f} deg")
            if kind == "cast" and d.cut_off:
                cut += 1  # Ran into the 3 s limit: the wand and the app reject it, so not caught
                if detail:
                    pos_list.append(f"{wins[k]['task']:24s} at {what} (cut off at the time limit)")
            elif kind == "cast":
                if is_cast(sess, wins[k], int(t_us[d.trigger]), int(t_us[d.end])) is False:
                    pos["cast"] += 1
                    if detail:
                        pos_list.append(f"{wins[k]['task']:24s} at {what}")
                else:
                    found[k] += 1
            elif kind == "between":
                pos["between"] += 1
                if detail:
                    pos_list.append(f"{'(between tasks)':24s} at {what}")
            elif kind in SCORED_FALSE:
                fps[kind] = fps.get(kind, 0) + 1
                if detail:
                    fp_list.append(f"{wins[k]['task']:24s} at {what}")
            else:
                info[kind] = info.get(kind, 0) + 1
        for k, n in found.items():
            w = wins[k]
            casts += w["expect"]
            hits += min(n, w["expect"])
            extras += max(0, n - w["expect"])
            if n < w["expect"] and detail:
                m = (rec["now_us"] >= w["a_us"]) & (rec["now_us"] < w["b_us"])
                peak = float(energy[m].max()) if m.any() else 0
                st = D.STATE_NAMES[int(rec["state"][np.argmax(m)])] if m.any() else "?"
                miss_list.append(f"{' + '.join(w['spells']):24s} at {(w['a_us'] - t0) / 1e6:6.1f} s: "
                                 f"peak energy {peak:.2f}, wand was {st}, answer {w.get('answer', 'none')}")
    nfp, npos = sum(fps.values()), sum(pos.values())
    score = hits - FP_WEIGHT * nfp - POS_WEIGHT * npos - EXTRA_WEIGHT * extras
    return {"score": score, "casts": casts, "hits": hits, "extras": extras, "cut": cut, "fp": nfp, "fps": fps,
            "pos": npos, "pos_by": pos, "info": info, "fp_list": fp_list, "pos_list": pos_list,
            "miss_list": miss_list}


def show(title, s, r):
    fps = ", ".join(f"{k} {v}" for k, v in sorted(r["fps"].items())) or "none"
    info = ", ".join(f"{k} {v}" for k, v in sorted(r["info"].items())) or "none"
    print(f"\n{title}: {D.fmt_settings(s)}")
    print(f"  casts caught {r['hits']}/{r['casts']}, false spells {r['fp']} ({fps}), "
          f"positioning moves {r['pos']} (in a cast {r['pos_by']['cast']}, between tasks "
          f"{r['pos_by']['between']}), casts caught in two pieces {r['extras']}, cut off at the time limit {r['cut']}")
    print(f"  spells for the recognizer to turn down: {info}")
    for line in r["fp_list"]:
        print(f"    false: {line}")
    for line in r["pos_list"]:
        print(f"    positioning: {line}")
    for line in r["miss_list"]:
        print(f"    missed: {line}")


def energy_report(sessions):
    """Smoothed motion energy by kind of window: the peak in each."""
    by_kind = {}
    for sess in sessions:
        rec = sess["records"]
        energy = D.ema(sess["raw"], sess["s0"]["alpha"], float(rec["energy"][0]))
        for w in sess["windows"]:
            m = (rec["now_us"] >= w["a_us"]) & (rec["now_us"] < w["b_us"])
            if m.any():
                by_kind.setdefault(w["kind"], []).append(float(energy[m].max()))
    print("\nPeak smoothed motion energy per window (min / median / 90th pct / max):")
    for kind, v in sorted(by_kind.items()):
        v = np.asarray(v)
        print(f"  {kind:9s} n={len(v):3d}  {v.min():5.2f} / {np.median(v):5.2f} / "
              f"{np.percentile(v, 90):5.2f} / {v.max():5.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("sessions", nargs="+", help="session folders (wildcards allowed)")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE",
                    help="evaluate these settings instead of searching (e.g. start=1.5 min_peak=3)")
    ap.add_argument("--search", choices=sorted(SEARCHES), default="thresholds",
                    help="which settings to search: the energy thresholds and timings, or the "
                         "positioning-move rules (aiming cone and ready limits)")
    ap.add_argument("--top", type=int, default=8, help="how many of the best settings to list")
    args = ap.parse_args()

    sessions = prepare(args.sessions)
    if not sessions:
        sys.exit("No usable sessions (folders with stream.bin, session.json and events.jsonl).")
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

    grid = SEARCHES[args.search]
    results = []
    combos = list(itertools.product(*grid.values()))
    for n, values in enumerate(combos, 1):
        s = dict(s0, **dict(zip(grid, values)))
        if (s["stop"] >= s["start"] or (s["min_peak"] and s["min_peak"] <= s["start"])
                or s["ready_min"] >= s["ready_max"]):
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
        print(f"  #{rank}: caught {r['hits']}/{r['casts']}, false {r['fp']} ({fps}), positioning {r['pos']}, "
              f"two pieces {r['extras']}  | {D.fmt_settings(s, tuple(grid))}")
    best = results[0][3]
    show("Best settings", best, evaluate(sessions, best, detail=True))
    print("\nA small set of sessions can make several settings look equally good: record more "
          "(different people, days, standing and sitting) before changing the firmware.")


if __name__ == "__main__":
    main()
