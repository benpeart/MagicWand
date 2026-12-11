#!/usr/bin/env python3
"""
wifi_capture_gestures.py

Receives captures from the wand over TCP (main/wifi_capture_task.cpp, capture
mode), plots each one, and saves the ones you accept as training data:
    data/raw/subjectXX/gesture_<label>/recNNNN.json

A capture (format 2, training/wand_capture.py) holds the raw IMU readings from
1 s before the trigger to the end of the spell, the wand's 64x4 normalized
spell, the firmware and IMU identity, and the settings that shaped it. This
script adds the label, subject, hand, session and time. Because the raw
readings are kept, the data stays valid when the normalizer or the spell
thresholds change: training recomputes the features from them.

Captures the wand rejected (too short, or too little tip movement) arrive too.
They are saved without asking, to data/raw/subjectXX/rejected/, so threshold
changes can later be checked against real casts. Training ignores them.

Each capture is checked against the PC build of the wand's normalizer
(build-host/wand_normalize.*, built by test/run_host_tests.ps1): a mismatch
means the PC and the wand would compute different features from the same
readings. The raw sample timing is checked too (100 Hz, no lost reports).

Usage:
  Training capture:
    python data/wifi_capture_gestures.py
  Live plotting only (nothing saved):
    python data/wifi_capture_gestures.py --verify-only
"""

import argparse
import json
import math
import re
import socket
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "training"))
import wand_capture  # noqa: E402

BASE_DIR = Path("data/raw")
SOCKET_TIMEOUT = 10.0
GUI_POLL_S = 0.1  # how often the plot window gets to repaint while waiting for a cast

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
]

plt.ion()
_gesture_fig = None
_normalizer_note_shown = False


def normalize_subject(subject_input: str) -> str:
    m = re.search(r"\d+", subject_input)
    if m:
        return f"subject{int(m.group()):02d}"
    s = re.sub(r"[^\w\-]", "_", subject_input.strip())
    return f"subject_{s}" if s else "subject01"


def next_record_number(folder: Path) -> int:
    folder.mkdir(parents=True, exist_ok=True)
    maxn = 0
    for p in folder.glob("rec*.json"):
        m = re.match(r"rec(\d{4})\.json$", p.name)
        if m:
            maxn = max(maxn, int(m.group(1)))
    return maxn + 1


def save_capture(folder: Path, cap: dict) -> Path:
    path = folder / f"rec{next_record_number(folder):04d}.json"
    with path.open("w", encoding="utf-8") as f:
        json.dump(cap, f, separators=(",", ":"))
    return path


def git_revision() -> str:
    try:
        return subprocess.run(["git", "describe", "--always", "--dirty"], cwd=REPO, capture_output=True,
                              text=True, timeout=5).stdout.strip() or "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def receive_capture(sock: socket.socket) -> Optional[dict]:
    """Reads one capture: a JSON document on one line."""
    chunks = []
    try:
        while True:
            buf = sock.recv(65536)
            if not buf:
                break
            chunks.append(buf)
            if b"\n" in buf:
                break
    except socket.timeout:
        print("WARN: timed out reading the capture.")
        return None
    except OSError as exc:
        print(f"ERROR: socket read failed: {exc}")
        return None
    try:
        cap = json.loads(b"".join(chunks).split(b"\n", 1)[0].decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        print(f"INVALID capture ({exc}). Is the wand running firmware that sends format 2?")
        return None
    if "record_size" in cap:
        print("Ignored a raw IMU stream (MQTT raw_stream): that's for tools/coach_detection.py.")
        return None
    if cap.get("format") != 2:
        print(f"INVALID capture: format {cap.get('format')}, expected 2")
        return None
    return cap


def check_capture(cap: dict) -> str:
    """Normalizer parity and sample timing, as one line."""
    global _normalizer_note_shown
    parts = []
    try:
        ok, msg = wand_capture.parity(cap)
        parts.append(f"PC normalizer: {'matches' if ok else 'MISMATCH'} ({msg})")
    except (FileNotFoundError, RuntimeError) as exc:
        if not _normalizer_note_shown:
            print(f"NOTE: can't check against the PC normalizer: {exc}")
            _normalizer_note_shown = True
    mean_ms, worst_ms, lost = wand_capture.timing_report(cap)
    timing = f"timing {1000 / mean_ms:.0f} Hz, worst gap {worst_ms:.0f} ms" if mean_ms else "timing ?"
    if lost:
        timing += f", {lost} LOST REPORTS"
    elif worst_ms > 25:
        timing += " (GAP)"
    parts.append(timing)
    return " | ".join(parts)


def plot_capture(cap: dict, label: str, count_saved: int) -> None:
    """Left: the normalized 2D spell (green start -> red end, tangent arrows).
    Middle: its 4 model input channels. Right: motion energy of the raw
    readings, with what the normalizer was given shaded and the trigger marked."""
    global _gesture_fig

    if _gesture_fig is None or not plt.fignum_exists(_gesture_fig.number):
        _gesture_fig = plt.figure("Magic Wand — Capture Viewer", figsize=(16, 5.2))
    _gesture_fig.clear()
    ax2d = _gesture_fig.add_subplot(1, 3, 1)
    ax1d = _gesture_fig.add_subplot(1, 3, 2)
    axe = _gesture_fig.add_subplot(1, 3, 3)

    status = cap.get("status", "?")
    feats = cap.get("features")
    if feats is not None:
        arr = np.asarray(feats, dtype=np.float32)
        x, z, dx, dz = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]
        n = len(x)
        pts = np.column_stack([x, z]).reshape(-1, 1, 2)
        segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(segs, cmap="RdYlGn_r", norm=plt.Normalize(0, n - 1), linewidths=3.5)
        lc.set_array(np.arange(n - 1))
        ax2d.add_collection(lc)
        ax2d.scatter([x[0]], [z[0]], color="#16a34a", s=110, zorder=5, edgecolors="black", label="Start")
        ax2d.scatter([x[-1]], [z[-1]], color="#dc2626", s=110, marker="X", zorder=5, edgecolors="black", label="End")
        step = max(1, n // 9)
        ax2d.quiver(x[::step], z[::step], dx[::step], dz[::step], angles="xy", scale_units="xy", scale=3.8,
                    color="#1e293b", alpha=0.75, width=0.006, zorder=4)
        lim = max(2.0, float(np.max(np.abs(np.concatenate([x, z])))) * 1.2)
        ax2d.set_xlim(-lim, lim)
        ax2d.set_ylim(-lim, lim)
        ax2d.legend(loc="upper right", fontsize=8.5)

        t = np.arange(n)
        ax1d.plot(t, x, label="x_norm", linewidth=2.0)
        ax1d.plot(t, z, label="z_norm", linewidth=2.0)
        ax1d.plot(t, dx, label="dx (tangent)", linestyle="--", alpha=0.8)
        ax1d.plot(t, dz, label="dz (tangent)", linestyle="--", alpha=0.8)
        ax1d.legend(loc="upper right", fontsize=8.5)
    else:
        ax2d.text(0.5, 0.5, f"Rejected by the wand:\n{status}", ha="center", va="center",
                  transform=ax2d.transAxes, fontsize=13, color="#dc2626")
        ax2d.set_xlim(-2, 2)
        ax2d.set_ylim(-2, 2)
    ax2d.set_aspect("equal", adjustable="box")
    ax2d.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax2d.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax2d.grid(True, alpha=0.3)
    ax2d.set_xlabel("x_norm  (← Caster Left | Caster Right →)", fontweight="bold")
    ax2d.set_ylabel("z_norm  (↓ Down | Up ↑)", fontweight="bold")
    ax2d.set_title(f"[{label}] {status} (saved: {count_saved})\n"
                   f"dur={cap.get('duration_ms', 0):.0f} ms | arc={math.degrees(cap.get('total_arc_rad', 0)):.1f}° | "
                   f"rms={math.degrees(cap.get('rms_scale_rad', 0)):.1f}°", fontweight="bold")
    ax1d.set_title("Model input channels [64 x 4]", fontweight="bold")
    ax1d.set_xlabel("Arc-length index")
    ax1d.grid(True, alpha=0.3)

    raw = np.asarray(cap.get("raw", []), dtype=np.float64)
    if len(raw):
        t_ms = raw[:, 0] / 1000.0
        energy = wand_capture.motion_energy(cap)
        s = cap.get("settings", {})
        axe.plot(t_ms, energy, color="#2563eb", linewidth=1.5, label="motion energy (raw)")
        a, b = cap["norm_start"], cap["norm_start"] + cap["norm_count"] - 1
        axe.axvspan(t_ms[a], t_ms[min(b, len(t_ms) - 1)], color="#fde68a", alpha=0.5, label="given to normalizer")
        axe.axvline(t_ms[min(cap["onset_idx"], len(t_ms) - 1)], color="#dc2626", linestyle="--", label="trigger")
        for key, color in (("moving_start_thresh", "#16a34a"), ("moving_stop_thresh", "#9333ea")):
            if key in s:
                axe.axhline(s[key], color=color, linestyle=":", linewidth=1, label=key.replace("_", " "))
        axe.legend(loc="upper right", fontsize=8)
    axe.set_title("Raw readings", fontweight="bold")
    axe.set_xlabel("ms")
    axe.grid(True, alpha=0.3)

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
    print("\nSpell labels:", ", ".join(RECOMMENDED_LABELS))
    lbl = input("Enter gesture label: ").strip().lower()
    lbl = re.sub(r"[^\w\-]", "_", lbl)
    return lbl if lbl else "negative"


def main() -> None:
    parser = argparse.ArgumentParser(description="Magic Wand capture server: plots and saves training captures")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="TCP port (default 5000)")
    parser.add_argument("--verify-only", action="store_true", help="plot every cast; save nothing")
    args = parser.parse_args()

    session = {}
    subject_dir: Optional[Path] = None
    gesture_label = "live_verify"
    if not args.verify_only:
        subject = normalize_subject(input("Enter subject name or number (e.g. 01): ").strip())
        hand = input("Casting hand [R/l]: ").strip().lower()
        notes = input("Session notes (optional, e.g. 'standing, living room'): ").strip()
        session = {"subject": subject, "hand": "left" if hand.startswith("l") else "right", "notes": notes,
                   "session": datetime.now().strftime("%Y%m%d-%H%M%S"), "pc_git": git_revision()}
        subject_dir = BASE_DIR / subject
        gesture_label = choose_label()
        print(f"Saving captures to: {subject_dir / f'gesture_{gesture_label}'}")
    else:
        print("Running in --verify-only mode (plotting only, no files written).")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(4)
    # Wake up regularly while waiting for the wand so the plot window keeps
    # repainting instead of freezing until the next spell arrives.
    srv.settimeout(GUI_POLL_S)
    print(f"Listening on {args.host}:{args.port} — wave the wand! (Ctrl-C to stop)\n")

    shown = 0
    try:
        while True:
            try:
                client, addr = srv.accept()
            except socket.timeout:
                pump_gui()
                continue
            client.settimeout(SOCKET_TIMEOUT)
            cap = receive_capture(client)
            client.close()
            if cap is None:
                continue
            shown += 1

            folder = subject_dir / f"gesture_{gesture_label}" if subject_dir else None
            saved = len(list(folder.glob("rec*.json"))) if folder and folder.exists() else 0
            plot_capture(cap, gesture_label, saved)
            status = cap.get("status")
            print(f"[#{shown}] {status} from {addr[0]}: dur={cap.get('duration_ms', 0):.0f} ms, "
                  f"arc={math.degrees(cap.get('total_arc_rad', 0)):.1f}°, {len(cap.get('raw', []))} raw | "
                  f"{check_capture(cap)}")

            if args.verify_only:
                continue

            cap.update(session, label=gesture_label, captured_at=datetime.now().isoformat(timespec="seconds"))
            if status != "ok":
                path = save_capture(subject_dir / "rejected", cap)
                print(f"Rejected by the wand; kept for threshold tuning -> {path}")
                continue

            action = prompt_action()
            if action == "y":
                path = save_capture(folder, cap)
                print(f"Saved -> {path}")
            elif action == "l":
                gesture_label = choose_label()
                print(f"Switched active folder to: {subject_dir / f'gesture_{gesture_label}'}")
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
