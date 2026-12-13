"""Screens spell shapes: how well could the wand tell them apart?

The wand only sees the path its tip draws, so a spell is only as good as it
is different from the other spells and from the motions people make anyway.
For each shape this reports:
  - recorded motions that were not casts of it (moving into position,
    handling, failed attempts, other spells), from data-collection sessions:
    how many came within 0.3 and 0.45 of it, and the closest;
  - the spell it is most like, whole (the same, reversed or mirrored) or in
    part (one is a piece of the other, which a split capture produces);
and, with --best N, the N shapes that are most different from each other.
The vocabulary rules (docs/spell_detection_design.md, Spell Vocabulary): no
spell may be another spell reversed, a piece of another, or a common handling
motion. Distances are the participant app's (collector/static/spells.js): 64
points evenly spaced along the path, centred, RMS radius 1, then the mean
point distance along the best alignment. The spells in use are 0.5 or more apart
as whole shapes; as pieces, Alohomora and Specialis Revelio come within 0.41.

Usage:
  python tools/spell_vocabulary.py                             the spells in use
  python tools/spell_vocabulary.py data/sessions/*/*           ...against recorded motions
  python tools/spell_vocabulary.py --candidates --best 6 data/sessions/*/*
Candidates (--candidates) are in tools/spell_candidates.json.
Documentation: tools/spell_vocabulary.md
"""
import argparse
import glob
import itertools
import json
import math
import os
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
SPELLS_JSON = REPO / "collector" / "static" / "spells.json"
CANDIDATES_JSON = Path(__file__).resolve().parent / "spell_candidates.json"
CLOSE, NEAR = 0.3, 0.45  # A cast within NEAR looks like that spell to the app (app.js MATCH_DIST)
PIECES = (("first half", 0, 120), ("second half", 120, 240), ("first 2/3", 0, 160),
          ("last 2/3", 80, 240), ("middle half", 60, 180))


# ---- shapes ---------------------------------------------------------------------

def resample(points, n):
    p = np.asarray(points, float)
    cum = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    s = np.linspace(0, cum[-1], n)
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


def recentre(pts):
    c = np.asarray(pts, float)
    c = c - c.mean(axis=0)
    return c / (math.sqrt((c ** 2).sum(axis=1).mean()) or 1.0)


def normalize(points, n=64):
    return recentre(resample(points, n))


def path_distance(a, b, band=12):
    """spells.js pathDistance: dynamic time warping in a band, mean point distance."""
    n, m = len(a), len(b)
    cost = np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1]).tolist()
    inf = float("inf")
    prev_d, prev_l = [0.0] + [inf] * m, [0] * (m + 1)
    for i in range(1, n + 1):
        d, ln = [inf] * (m + 1), [0] * (m + 1)
        row = cost[i - 1]
        for j in range(max(1, i - band), min(m, i + band) + 1):
            best, bl = prev_d[j - 1], prev_l[j - 1]
            if prev_d[j] < best:
                best, bl = prev_d[j], prev_l[j]
            if d[j - 1] < best:
                best, bl = d[j - 1], ln[j - 1]
            d[j], ln[j] = best + row[j - 1], bl + 1
        prev_d, prev_l = d, ln
    return prev_d[m] / prev_l[m]


class Shape:
    def __init__(self, sid, name, points, in_use):
        self.id, self.name, self.in_use = sid, name, in_use
        self.ref = normalize(points)
        self.reverse = normalize(points[::-1])
        self.mirror = normalize([[-x, z] for x, z in points])
        dense = resample(points, 240)
        self.pieces = {name: normalize(dense[a:b]) for name, a, b in PIECES}


def load_shapes(with_candidates):
    spells = json.loads(SPELLS_JSON.read_text(encoding="utf-8"))
    shapes = [Shape(k, spells["spells"][k]["name"], spells["spells"][k]["points"], True) for k in spells["order"]]
    if with_candidates:
        cands = json.loads(CANDIDATES_JSON.read_text(encoding="utf-8"))["candidates"]
        shapes += [Shape(k, v["name"], v["points"], False) for k, v in cands.items()]
    return shapes


def likeness(a, b):
    """How alike two shapes are: (whole, how) for the same shape, reversed or
    mirrored, and (piece, how) for one being a piece of the other."""
    whole = min((path_distance(a.ref, b.ref), "same shape"),
                (path_distance(a.ref, b.reverse), "reversed"),
                (path_distance(a.ref, b.mirror), "mirrored"))
    piece = min([(path_distance(a.ref, p), f"{a.id} ~ {pn} of {b.id}") for pn, p in b.pieces.items()] +
                [(path_distance(p, b.ref), f"{b.id} ~ {pn} of {a.id}") for pn, p in a.pieces.items()])
    return whole, piece


def confusion(whole, piece):
    """One number for how easily two shapes are confused. A piece match counts a
    little less: the wand has to split a capture to produce it."""
    return min(whole[0], piece[0] + 0.1)


# ---- recorded motions -----------------------------------------------------------

def recorded_motions(patterns):
    """(label, path) for every capture with a drawing in the session folders:
    label is the spell for a cast judged good, else "" (any other motion)."""
    out = []
    for pattern in patterns:
        for folder in sorted(glob.glob(pattern)) or [pattern]:
            folder = Path(folder)
            events_path = folder / "events.jsonl"
            if not events_path.exists():
                events_path = folder.parent / f"{folder.name}.events.jsonl"
            if not (folder / "captures").is_dir() or not events_path.exists():
                continue
            events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines() if line]
            good = {}
            for e in events:
                if e["type"] != "judgement" or not e.get("capture"):
                    continue
                asked = e.get("task", "").split(":")[1] if ":" in e.get("task", "") else ""
                if e["value"] == "good":
                    good[e["capture"]] = asked
                elif e["value"] == "wrong_spell" and e.get("cast_spell"):
                    good[e["capture"]] = e["cast_spell"]
            for e in events:
                if e["type"] != "capture":
                    continue
                cap = json.loads((folder / "captures" / e["file"]).read_text(encoding="utf-8"))
                if cap.get("features"):
                    out.append((good.get(e["file"], ""), recentre([[q[0], q[1]] for q in cap["features"]])))
    return out


# ---- report ---------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("sessions", nargs="*", help="data-collection session folders (wildcards allowed)")
    ap.add_argument("--candidates", action="store_true", help="also screen tools/spell_candidates.json")
    ap.add_argument("--best", type=int, default=0, metavar="N", help="list the N shapes most different from each other")
    ap.add_argument("--max-close", type=int, default=2,
                    help="--best leaves out shapes with more recorded motions than this within 0.3 (default 2)")
    ap.add_argument("--exclude", nargs="*", default=[], metavar="SHAPE",
                    help="--best leaves these out too (e.g. ones the vocabulary rules rule out)")
    args = ap.parse_args()

    shapes = load_shapes(args.candidates)
    motions = recorded_motions(args.sessions)
    print(f"{len(shapes)} shapes, {len(motions)} recorded motions "
          f"({sum(1 for label, _ in motions if label)} of them good casts)\n")

    pairs = {}
    for a, b in itertools.combinations(shapes, 2):
        pairs[(a.id, b.id)] = pairs[(b.id, a.id)] = likeness(a, b)

    close = {}
    print(f"{'shape':24} {'<0.3':>5} {'<0.45':>5} {'nearest':>7}   {'most like (whole)':32} most like (in part)")
    for s in shapes:
        ds = sorted(path_distance(path, s.ref) for label, path in motions if label != s.id)
        close[s.id] = sum(d < CLOSE for d in ds)
        others = [o for o in shapes if o is not s]
        w = min((pairs[(s.id, o.id)][0], o.id) for o in others)
        p = min((pairs[(s.id, o.id)][1], o.id) for o in others)
        nearest = f"{ds[0]:7.2f}" if ds else "      -"
        mark = "*" if s.in_use else " "
        print(f"{mark}{s.id:23} {close[s.id]:5d} {sum(d < NEAR for d in ds):5d} {nearest}   "
              f"{w[1]:18} {w[0][0]:.2f} {w[0][1]:10}  {p[0][0]:.2f} {p[0][1]}")
    print("* in use (collector/static/spells.json)")

    if args.best:
        pool = [s.id for s in shapes if close[s.id] <= args.max_close and s.id not in args.exclude]
        conf = {k: confusion(*v) for k, v in pairs.items()}
        ranked = []
        for combo in itertools.combinations(pool, args.best):
            ds = sorted(conf[(a, b)] for a, b in itertools.combinations(combo, 2))
            ranked.append((ds[0], sum(ds[:3]), combo))
        ranked.sort(reverse=True)
        print(f"\nMost different {args.best} of {len(pool)} shapes (smallest distance between two of them, "
              f"then the three smallest added up):")
        for lo, lo3, combo in ranked[:5]:
            print(f"  {lo:.2f}  {lo3:.2f}  " + ", ".join(combo))


if __name__ == "__main__":
    main()
