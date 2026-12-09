#!/usr/bin/env python3
"""
wifi_capture_gestures.py

Receives 64-point, 4-channel arc-length normalized 2D spells over TCP from
main/wifi_capture_task.cpp, plots the cast spell in real time on a 2D caster
plane (with green->red progression and tangent arrows) so you can visually
verify normalization quality, and optionally saves confirmed captures to:
    data/raw/subjectXX/gesture_<label>/recNNNN.csv

Usage:
  Training capture mode:
    python data/wifi_capture_gestures.py --host 0.0.0.0 --port 5000

  Live 2D visual verification only (no prompts, instant re-plot on every cast):
    python data/wifi_capture_gestures.py --verify-only
"""

import argparse
import math
import re
import socket
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

BASE_DIR = Path("data/raw")
SOCKET_TIMEOUT = 5.0
GUI_POLL_S = 0.1  # how often the plot window gets to repaint while waiting for a cast
SAMPLES_PER_GESTURE = 64  # Must match INFERENCE_WINDOW_SAMPLES in main/data_types.h

RECOMMENDED_LABELS = [
    "negative",
    "lumos",
    "nox",
    "avada_kedavra",
    "arresto_momentum",
    "aparecium",
    "expecto_patronum",
    "wingardium_leviosa",
    "expelliarmus",
    "riddikulus",
    "morsmorde",
]

plt.ion()
_gesture_fig = None


def normalize_subject(subject_input: str) -> str:
    m = re.search(r"\d+", subject_input)
    if m:
        return f"subject{int(m.group()):02d}"
    s = re.sub(r"[^\w\-]", "_", subject_input.strip())
    return f"subject_{s}" if s else "subject01"


def next_record_number(folder: Path) -> int:
    folder.mkdir(parents=True, exist_ok=True)
    maxn = 0
    for p in folder.glob("rec*.csv"):
        m = re.match(r"rec(\d{4})\.csv$", p.name)
        if m:
            maxn = max(maxn, int(m.group(1)))
    return maxn + 1


def save_capture(
    folder: Path,
    recnum: int,
    meta_line: Optional[str],
    header: str,
    samples: List[str],
) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    filename = folder / f"rec{recnum:04d}.csv"
    with filename.open("w", newline="", encoding="utf-8") as f:
        if meta_line:
            f.write(meta_line + "\n")
        f.write(header + "\n")
        for row in samples:
            f.write(row + "\n")
    return filename


def parse_metadata(meta_line: Optional[str]) -> Dict[str, float]:
    meta: Dict[str, float] = {}
    if not meta_line:
        return meta
    clean = meta_line.lstrip("#").strip()
    for part in clean.split(","):
        if "=" in part:
            k, v = part.split("=", 1)
            try:
                meta[k.strip()] = float(v.strip())
            except ValueError:
                pass
    return meta


def receive_gesture(sock: socket.socket) -> Tuple[Optional[str], Optional[str], List[str]]:
    """Read entire buffered TCP transfer cleanly until EOF."""
    chunks: List[bytes] = []
    try:
        while True:
            buf = sock.recv(4096)
            if not buf:
                break
            chunks.append(buf)
    except socket.timeout:
        print("WARN: Socket timed out while reading gesture payload.")
    except Exception as exc:
        print(f"ERROR: Socket read failed: {exc}")
        return None, None, []

    raw_text = b"".join(chunks).decode("utf-8", errors="replace")
    lines = [ln.strip() for ln in raw_text.splitlines() if ln.strip()]
    if not lines:
        return None, None, []

    meta_line = None
    idx = 0
    if lines[0].startswith("#"):
        meta_line = lines[0]
        idx = 1

    if idx >= len(lines):
        return meta_line, None, []

    header = lines[idx]
    samples = lines[idx + 1 :]
    if len(samples) != SAMPLES_PER_GESTURE:
        print(
            f"INVALID capture: expected {SAMPLES_PER_GESTURE} rows, got {len(samples)} "
            f"(header='{header}')"
        )
        return meta_line, None, []

    return meta_line, header, samples


def plot_spell_2d(
    header: str,
    samples: List[str],
    meta: Dict[str, float],
    label: str,
    count_saved: int,
) -> None:
    """
    Plots the normalized 2D wand tip trajectory on a caster-facing plane:
      - Left: 2D plane (x_norm vs z_norm) with green->red stroke progression,
              start circle, end marker, and (dx, dz) directional quiver arrows.
      - Right: 4-channel normalized waveforms over arc-length index 0..63.
    """
    global _gesture_fig

    cols = [c.strip().lower() for c in header.split(",")]
    arr = np.array([[float(v) for v in row.split(",")] for row in samples], dtype=np.float32)

    try:
        ix = cols.index("x_norm")
        iz = cols.index("z_norm")
        idx_c = cols.index("dx")
        idz_c = cols.index("dz")
    except ValueError:
        print(f"ERROR: Unexpected CSV header '{header}' (expected idx,x_norm,z_norm,dx,dz)")
        return

    x = arr[:, ix]
    z = arr[:, iz]
    dx = arr[:, idx_c]
    dz = arr[:, idz_c]
    n = len(x)

    if _gesture_fig is None or not plt.fignum_exists(_gesture_fig.number):
        _gesture_fig = plt.figure("Magic Wand — Real-Time 2D Spell Visualizer", figsize=(11.5, 5.5))

    _gesture_fig.clear()
    ax2d = _gesture_fig.add_subplot(1, 2, 1)
    ax1d = _gesture_fig.add_subplot(1, 2, 2)

    # Color-graded 2D stroke from green (start) -> yellow -> red (end)
    pts = np.column_stack([x, z]).reshape(-1, 1, 2)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, cmap="RdYlGn_r", norm=plt.Normalize(0, n - 1), linewidths=3.5)
    lc.set_array(np.arange(n - 1))
    ax2d.add_collection(lc)

    # Start & end markers
    ax2d.scatter([x[0]], [z[0]], color="#16a34a", s=110, zorder=5, edgecolors="black", label="Start (i=0)")
    ax2d.scatter([x[-1]], [z[-1]], color="#dc2626", s=110, marker="X", zorder=5, edgecolors="black", label=f"End (i={n-1})")

    # Tangent direction arrows every 7 samples
    step = max(1, n // 9)
    ax2d.quiver(
        x[::step],
        z[::step],
        dx[::step],
        dz[::step],
        angles="xy",
        scale_units="xy",
        scale=3.8,
        color="#1e293b",
        alpha=0.75,
        width=0.006,
        zorder=4,
    )

    lim = max(2.0, float(np.max(np.abs(np.concatenate([x, z])))) * 1.2)
    ax2d.set_xlim(-lim, lim)
    ax2d.set_ylim(-lim, lim)
    ax2d.set_aspect("equal", adjustable="box")
    ax2d.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax2d.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax2d.grid(True, alpha=0.3)
    ax2d.set_xlabel("x_norm  (← Caster Left | Caster Right →)", fontweight="bold")
    ax2d.set_ylabel("z_norm  (↓ Down | Up ↑)", fontweight="bold")

    dur_ms = meta.get("duration_ms", 0.0)
    arc_deg = math.degrees(meta.get("total_arc_rad", 0.0))
    rms_deg = math.degrees(meta.get("rms_scale_rad", 0.0))
    ax2d.set_title(
        f"2D Normalized Spell [{label}] (saved: {count_saved})\n"
        f"dur={dur_ms:.0f} ms | arc={arc_deg:.1f}° | rms={rms_deg:.1f}°",
        fontweight="bold",
    )
    ax2d.legend(loc="upper right", fontsize=8.5)

    # Right subplot: 4-channel ML input tensor preview
    t = np.arange(n)
    ax1d.plot(t, x, label="x_norm", linewidth=2.0)
    ax1d.plot(t, z, label="z_norm", linewidth=2.0)
    ax1d.plot(t, dx, label="dx (tangent)", linestyle="--", alpha=0.8)
    ax1d.plot(t, dz, label="dz (tangent)", linestyle="--", alpha=0.8)
    ax1d.set_title("ML Input Channels [64 x 4]", fontweight="bold")
    ax1d.set_xlabel("Arc-Length Resampled Index")
    ax1d.set_ylabel("Normalized Value")
    ax1d.grid(True, alpha=0.3)
    ax1d.legend(loc="upper right", fontsize=8.5)

    _gesture_fig.tight_layout()
    # Draw now, not draw_idle(): a scheduled redraw only runs when the GUI event
    # loop next gets time, which made the window show the previous spell.
    _gesture_fig.canvas.draw()
    plt.pause(0.05)


def pump_gui() -> None:
    """Let the plot window process its events (repaint, resize, close) between casts."""
    if _gesture_fig is not None and plt.fignum_exists(_gesture_fig.number):
        _gesture_fig.canvas.flush_events()


def prompt_action() -> str:
    while True:
        ans = input("Action — [y] save | [n] discard | [l] change label | [q] quit: ").strip().lower()
        if ans in ("", "y", "yes"):
            return "y"
        if ans in ("n", "no"):
            return "n"
        if ans in ("l", "label"):
            return "l"
        if ans in ("q", "quit"):
            return "q"
        print("Enter y, n, l, or q.")


def choose_label() -> str:
    print("\nRecommended spell labels:", ", ".join(RECOMMENDED_LABELS))
    lbl = input("Enter gesture label: ").strip().lower()
    lbl = re.sub(r"[^\w\-]", "_", lbl)
    return lbl if lbl else "negative"


def main() -> None:
    parser = argparse.ArgumentParser(description="Real-time 2D Magic Wand spell visualizer & capture server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="TCP port (default 5000)")
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Live 2D visual verification mode: plot every cast immediately without save prompts",
    )
    args = parser.parse_args()

    subject_dirname = "verify"
    gesture_label = "live_verify"
    gesture_folder: Optional[Path] = None

    if not args.verify_only:
        subject_dirname = normalize_subject(input("Enter subject name or number (e.g. 01): ").strip())
        gesture_label = choose_label()
        gesture_folder = BASE_DIR / subject_dirname / f"gesture_{gesture_label}"
        gesture_folder.mkdir(parents=True, exist_ok=True)
        print(f"Saving captures to: {gesture_folder}")
    else:
        print("Running in --verify-only mode (real-time 2D plotting, no files written).")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(4)
    # Wake up regularly while waiting for the wand so the plot window keeps
    # repainting instead of freezing until the next spell arrives.
    srv.settimeout(GUI_POLL_S)
    print(f"Listening on {args.host}:{args.port} — wave the wand! (Ctrl-C to stop)\n")

    saved_in_session = 0
    try:
        while True:
            try:
                client, addr = srv.accept()
            except socket.timeout:
                pump_gui()
                continue
            client.settimeout(SOCKET_TIMEOUT)
            meta_line, header, samples = receive_gesture(client)
            client.close()

            if header is None or len(samples) != SAMPLES_PER_GESTURE:
                continue

            meta = parse_metadata(meta_line)
            existing_count = len(list(gesture_folder.glob("rec*.csv"))) if gesture_folder else saved_in_session
            plot_spell_2d(header, samples, meta, gesture_label, existing_count)

            if args.verify_only:
                saved_in_session += 1
                print(
                    f"[#{saved_in_session}] Plotted spell from {addr[0]} "
                    f"(dur={meta.get('duration_ms', 0):.0f} ms, "
                    f"arc={math.degrees(meta.get('total_arc_rad', 0)):.1f}°)"
                )
                continue

            action = prompt_action()
            if action == "y" and gesture_folder is not None:
                recnum = next_record_number(gesture_folder)
                path = save_capture(gesture_folder, recnum, meta_line, header, samples)
                saved_in_session += 1
                print(f"Saved -> {path}")
            elif action == "l":
                gesture_label = choose_label()
                gesture_folder = BASE_DIR / subject_dirname / f"gesture_{gesture_label}"
                gesture_folder.mkdir(parents=True, exist_ok=True)
                print(f"Switched active folder to: {gesture_folder}")
            elif action == "q":
                break
            else:
                print("Discarded.")
    except KeyboardInterrupt:
        print("\nExiting.")
    finally:
        srv.close()


if __name__ == "__main__":
    main()
