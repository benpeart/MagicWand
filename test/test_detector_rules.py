"""Host test: the positioning-move rules in the Python detector (tools/detector.py).

Replays made-up streams: the wand raised to 68 deg (a Lumos-like stroke), held
there, then lowered. Without the rules the lowering is a second spell; with
either rule it isn't, and the wand arms again once it is held still pointing
forward. The firmware (main/gesture_task.cpp) must behave the same; recorded
sessions check that (tools/detector.py check_parity).

Run: python test/test_detector_rules.py   (exit 77 = skipped: numpy missing)
"""
import math
import os
import sys
import unittest

try:
    import numpy as np
except ImportError:
    print("numpy not installed: skipping")
    sys.exit(77)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import detector as D  # noqa: E402

STABLE = 3  # Any IMU stability class but ON_TABLE


def stream(segments, stability=STABLE):
    """Records at 100 Hz from (ms, pitch from, pitch to, moving) segments. Moving
    readings spin at 3 rad/s (motion energy 2), or at `moving` rad/s when it is a
    number; still ones don't move."""
    rows = []
    for ms, p0, p1, moving in segments:
        n = ms // 10
        for k in range(n):
            rows.append((p0 + (p1 - p0) * (k + 1) / n, moving))
    rec = np.zeros(len(rows), dtype=D.RECORD)
    for i, (pitch, moving) in enumerate(rows):
        half = math.radians(pitch) / 2  # Rotation about y: the shaft (-x) pitches up by `pitch`
        rec[i]["t_us"] = rec[i]["now_us"] = 1_000_000 + i * D.SAMPLE_US
        rec[i]["qw"], rec[i]["qy"] = math.cos(half), math.sin(half)
        rec[i]["gx"] = 3.0 if moving is True else float(moving)
        rec[i]["stability"] = stability
        rec[i]["seq"] = i % 256
    return rec


def spells(rec, **settings):
    s = dict(D.FIRMWARE, **settings)
    states = np.empty(len(rec), dtype=np.uint8)
    found = [d for d in D.run(rec, s, initial_state=D.SETTLING, states_out=states) if d.kind == "spell"]
    return found, states


# Arm at 0 deg, raise to 68 deg (a spell), hold, lower to 0 deg, hold, cast again.
RAISE_AND_LOWER = [(500, 0, 0, False), (400, 0, 68, True), (500, 68, 68, False),
                   (300, 68, 0, True), (500, 0, 0, False), (400, 0, 30, True), (500, 30, 30, False)]


class PositioningRules(unittest.TestCase):
    def test_without_rules_the_lowering_is_a_spell(self):
        found, _ = spells(stream(RAISE_AND_LOWER), **D.RULES_OFF)
        self.assertEqual(len(found), 3)  # raise, lowering, cast

    def test_aim_checked_where_the_motion_began(self):
        found, _ = spells(stream(RAISE_AND_LOWER), aim_at_onset=1, ready_min=-90, ready_max=90)
        self.assertEqual(len(found), 2)  # the lowering began at 68 deg, outside the cone

    def test_arms_only_when_ready(self):
        found, states = spells(stream(RAISE_AND_LOWER), aim_at_onset=0, ready_min=-45, ready_max=65)
        self.assertEqual(len(found), 2)
        held_high = 900 // 10 + 300 // 10  # well into the hold at 68 deg
        self.assertEqual(states[held_high], D.COOLDOWN)

    def test_both_rules_still_catch_casts_from_ready(self):
        found, states = spells(stream(RAISE_AND_LOWER))  # firmware settings: both rules on
        self.assertEqual(len(found), 2)
        self.assertEqual(states[-1], D.IDLE)  # armed again after the last cast, at 30 deg

    def test_never_arms_held_still_outside_ready(self):
        _, states = spells(stream([(1000, 80, 80, False)]))
        self.assertTrue(np.all(states == D.SETTLING))
        _, states = spells(stream([(1000, 80, 80, False)]), **D.RULES_OFF)
        self.assertEqual(states[-1], D.IDLE)


class Classification(unittest.TestCase):
    def test_never_arms_before_the_imu_classes_it_in_hand(self):
        rec = stream([(1000, 0, 0, False)], stability=0)  # UNKNOWN: just after a boot
        _, states = spells(rec)
        self.assertTrue(np.all(states == D.SETTLING))
        rec["stability"][50:] = STABLE
        _, states = spells(rec)
        self.assertEqual(states[-1], D.IDLE)
        self.assertTrue(np.all(states[:50] == D.SETTLING))


class ArmOnRotation(unittest.TestCase):
    def test_arms_on_rotation_alone(self):
        # Held still (no rotation) but the linear acceleration reads 2 m/s^2, as
        # after a wake while the BNO085's gravity estimate catches up.
        rec = stream([(1000, 0, 0, False)])
        rec["az"] = 2.0
        _, states = spells(rec, arm_gyro=1)  # The candidate rule
        self.assertEqual(states[-1], D.IDLE)
        _, states = spells(rec)  # The firmware: never armed
        self.assertTrue(np.all(states == D.SETTLING))


# Arm at 0 deg, a fast stroke (energy about 6.7), then a slow drift back for 3.5 s
# (energy about 0.8: above the stop threshold, below 15 % of the stroke's peak).
FAST_THEN_DRIFT = [(500, 0, 0, False), (400, 0, 20, 10.0), (3500, 20, 10, 1.2), (500, 10, 10, False)]


class RelativeEnd(unittest.TestCase):
    def test_without_it_the_drift_runs_into_the_time_limit(self):
        found, _ = spells(stream(FAST_THEN_DRIFT), stop_rel=0.0)
        self.assertEqual(len(found), 1)
        self.assertTrue(found[0].cut_off)

    def test_the_spell_ends_soon_after_the_fast_part(self):
        found, _ = spells(stream(FAST_THEN_DRIFT))  # firmware settings: stop_rel 0.15
        self.assertEqual(len(found), 1)
        self.assertFalse(found[0].cut_off)
        fast_end = (500 + 400) // 10
        self.assertLess(found[0].end - fast_end, (D.FIRMWARE["still_ms"] + 150) // 10)


if __name__ == "__main__":
    unittest.main()
