"""Reads wand captures and runs the wand's own spell normalizer on them.

A capture (format 2) is one JSON file per cast, written by
data/wifi_capture_gestures.py: the wand's identity and settings, its result
and 64x4 normalized spell, and the raw IMU readings it came from (from 1 s
before the trigger to the end of the spell). See docs/training_and_deployment.md.

The normalizer is main/gesture_normalize.cpp itself, built for the PC as a
shared library by test/run_host_tests.ps1 (build-host/wand_normalize.dll, or
libwand_normalize.so / .dylib elsewhere; WAND_NORMALIZE_LIB overrides the path).
So training features come from the same code as on the wand, and a normalizer
change only means recomputing them from the raw readings.
"""
import ctypes
import json
import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
SAMPLES = 64
CHANNELS = 4
# Largest difference between the wand's features and the PC's for the same raw
# readings: the two compilers' float maths differ in the last bits.
PARITY_TOLERANCE = 1e-3


class RawImuSample(ctypes.Structure):
    """main/data_types.h RawImuSample (checked against the library's sizeof)."""
    _fields_ = [("timestamp_us", ctypes.c_int64)] + \
        [(n, ctypes.c_float) for n in ("ax", "ay", "az", "gx", "gy", "gz", "qw", "qx", "qy", "qz")] + \
        [("accuracy", ctypes.c_uint8), ("stability", ctypes.c_uint8), ("seq", ctypes.c_uint8)]


_lib = None


def library_path():
    env = os.environ.get("WAND_NORMALIZE_LIB")
    if env:
        return Path(env)
    names = {"win32": "wand_normalize.dll", "darwin": "libwand_normalize.dylib"}
    return REPO / "build-host" / names.get(sys.platform, "libwand_normalize.so")


def normalizer():
    """The loaded normalizer library. Raises FileNotFoundError if it isn't built."""
    global _lib
    if _lib is None:
        path = library_path()
        if not path.exists():
            raise FileNotFoundError(f"{path} not found: build it with .\\test\\run_host_tests.ps1")
        lib = ctypes.CDLL(str(path))
        lib.wand_raw_sample_size.restype = ctypes.c_int
        lib.wand_normalize.restype = ctypes.c_int
        lib.wand_normalize.argtypes = [ctypes.POINTER(RawImuSample), ctypes.c_int, ctypes.c_int,
                                       ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
        lib.wand_normalizer_settings_json.restype = ctypes.c_char_p
        if lib.wand_raw_sample_size() != ctypes.sizeof(RawImuSample):
            raise RuntimeError(f"{path}: RawImuSample is {lib.wand_raw_sample_size()} bytes there, "
                               f"{ctypes.sizeof(RawImuSample)} here: update RawImuSample in {__file__}")
        _lib = lib
    return _lib


def normalizer_settings():
    """The normalizer settings compiled into the library."""
    return json.loads(normalizer().wand_normalizer_settings_json().decode())


def load(path):
    with open(path, encoding="utf-8") as f:
        cap = json.load(f)
    if cap.get("format") != 2:
        raise ValueError(f"{path}: not a format-2 capture")
    return cap


def raw_array(cap):
    """Raw readings as an (N, 14) float64 array in raw_cols order; t_us is absolute."""
    raw = np.asarray(cap["raw"], dtype=np.float64)
    if raw.size:
        raw[:, 0] += cap.get("t0_us", 0)
    return raw


def motion_energy(cap):
    """The wand's motion energy per raw reading: |lin accel| / ref + |gyro| / ref (unsmoothed)."""
    raw = np.asarray(cap["raw"], dtype=np.float64)
    s = cap.get("settings", {})
    return (np.linalg.norm(raw[:, 1:4], axis=1) / s.get("motion_accel_ref_mps2", 2.0) +
            np.linalg.norm(raw[:, 4:7], axis=1) / s.get("motion_gyro_ref_radps", 1.5))


def normalize(cap, start=None, count=None, onset=None):
    """Runs the wand's normalizer on raw[start:start+count] with onset hint onset
    (an index into raw). Defaults: exactly what the wand gave it. Returns
    (features (64, 4) or None if rejected, {"duration_ms", "total_arc_rad", "rms_scale_rad"})."""
    lib = normalizer()
    start = cap["norm_start"] if start is None else start
    count = cap["norm_count"] if count is None else count
    onset = cap["onset_idx"] if onset is None else onset
    rows = cap["raw"][start:start + count]
    buf = (RawImuSample * len(rows))()
    t0 = cap.get("t0_us", 0)
    for b, r in zip(buf, rows):
        b.timestamp_us = int(t0 + r[0])
        b.ax, b.ay, b.az, b.gx, b.gy, b.gz, b.qw, b.qx, b.qy, b.qz = r[1:11]
        b.accuracy, b.stability, b.seq = int(r[11]), int(r[12]), int(r[13])
    feats = (ctypes.c_float * (SAMPLES * CHANNELS))()
    meta = (ctypes.c_float * 3)()
    n = lib.wand_normalize(buf, len(rows), onset - start, feats, meta)
    info = {"duration_ms": meta[0], "total_arc_rad": meta[1], "rms_scale_rad": meta[2]}
    if n != SAMPLES:
        return None, info
    return np.frombuffer(feats, dtype=np.float32).reshape(SAMPLES, CHANNELS).copy(), info


def parity(cap):
    """Checks the PC normalizer against the wand's result for this capture.
    Returns (ok, message)."""
    feats, _ = normalize(cap)
    wand = cap.get("features")
    if wand is None and feats is None:
        return True, "both rejected"
    if wand is None or feats is None:
        return False, f"wand {'rejected' if wand is None else 'accepted'}, PC {'rejected' if feats is None else 'accepted'}"
    diff = float(np.max(np.abs(np.asarray(wand, dtype=np.float32) - feats)))
    return diff <= PARITY_TOLERANCE, f"max difference {diff:.2e}"


def timing_report(cap):
    """Sample timing of the raw readings: (mean interval ms, worst interval ms, lost reports)."""
    raw = np.asarray(cap["raw"], dtype=np.float64)
    if len(raw) < 2:
        return 0.0, 0.0, 0
    dt = np.diff(raw[:, 0]) / 1000.0
    seq = raw[:, 13].astype(int)
    lost = int(np.sum((np.diff(seq) % 256) - 1))
    return float(np.mean(dt)), float(np.max(dt)), lost
