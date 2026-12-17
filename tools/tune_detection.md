# tune_detection.py and detector.py — Tuning the Spell Detector

[tools/tune_detection.py](tune_detection.py) · [tools/detector.py](detector.py) · [All tools](README.md)

The spell detector ([main/gesture_task.cpp](../main/gesture_task.cpp)) decides when a spell starts and ends. Its settings were first set by hand. These tools set them from recorded data instead: they replay the data-collection sessions through a Python copy of the detector, with any settings, and score each setting by what the person was doing at the time. Why it matters, and what the first sessions showed, is in [spell_detection_design.md §7](../docs/spell_detection_design.md#7-positioning-moves).

The sessions live on the home server. Copy them into `data/sessions/` (git ignores `data/`) before running either tool:

```bash
scp -r ben@MediaCenter:docker/magicwand/data/sessions data/
```

## detector.py

The firmware's detector state machine in Python (settling, armed, recording, cooldown), with the positioning-move rules (arm only when held still within the ready pitch limits; check the aiming cone where the motion began), plus loading a session folder:
* `load_session(folder)` reads `session.json`, the raw stream `stream.bin` and the timeline `events.jsonl` ([session layout](../docs/data_collection.md#9-session-data)), and maps the server's clock to the wand's. If the wand restarted mid-session, only the part before the restart is used.
* `run(records, settings)` replays the stream and returns what the detector would have caught.
* `check_parity()` replays with the firmware's own settings and compares the result with the states the wand recorded. A difference means the Python copy no longer matches the firmware.

Run on its own, it checks parity for each session:

```bash
python tools/detector.py data/sessions/*/*                 # wildcards work in any shell
```

**Keep it in step with `gesture_task.cpp`.** The settings it knows are in `FIRMWARE` at the top of the file; the stream's header overrides them with the values the wand reported. Sessions recorded before the positioning-move rules have no `aim_at_onset` in their header, so they replay with both rules off (`RULES_OFF`) and still match what the wand did. Not modelled: the pause while a spell's effect plays, which only recognize builds have (sessions are recorded with capture builds).

## tune_detection.py

```bash
python tools/tune_detection.py data/sessions/*/*                        # report, then search the thresholds
python tools/tune_detection.py data/sessions/*/* --search rules         # search the positioning-move rules
python tools/tune_detection.py data/sessions/<person>/* --set still_ms=180 start=1.5
python tools/tune_detection.py data/sessions/*/* --set ready_min=-15 ready_max=55
```

| Option | Meaning |
| :--- | :--- |
| `sessions` | Session folders; wildcards allowed |
| `--set KEY=VALUE ...` | Evaluate these settings instead of searching (keys: `start`, `stop`, `alpha`, `still_ms`, `min_ms`, `max_ms`, `pitch_min`, `pitch_max`, `ready_min`, `ready_max`, `aim_at_onset` (0 or 1), `min_peak`, `stop_rel`, ...) |
| `--search thresholds\|rules` | What to search: the energy thresholds and timings (default), or the positioning-move rules: `aim_at_onset`, the aiming cone `pitch_min`/`pitch_max` and the ready limits `ready_min`/`ready_max` |
| `--top N` | How many of the best settings to list (default 8) |

It turns each session's timeline into windows, from the app's `step` events:
* **cast:** from "Cast!" until the answer. It expects one spell (two for a back-to-back pair). A detection that overlaps the capture the person judged is the cast; any other is a **positioning move** (the move into position, or back), as is one the person answered "I moved into position first" for. Windows without a judged capture count their first detections as the cast.
* **handling** and **still:** any spell here is a false spell, the detector's fault.
* **between tasks:** a spell here is counted as a positioning move (mostly bringing the wand back after a cast).
* **pointing** and **not a spell:** reported but not scored, because the recognizer, not the detector, must turn those down.

Then it reports:
1. The peak motion energy in each kind of window, so thresholds can be read off.
2. The firmware's settings: casts caught, false spells and positioning moves (each with its task, time, peak energy, length and pitch at start and end), casts caught in two pieces, casts cut off at the 3 s limit (the wand blinks red and the app discards them, so they count as missed), and each missed cast with the wand's state and the person's answer.
3. Without `--set`, a grid search. `--search thresholds` varies `start`, `stop`, `still_ms` (150–300 ms), `min_ms` and `min_peak` (a minimum peak energy, a candidate rule that is off in the firmware). `stop_rel` (0.15 in the firmware since 2.4.1; sessions recorded before then replay with 0) ends a spell when the energy stays below that fraction of the spell's peak (or `stop`, if higher) for `still_ms`, so drifting slowly after a fast spell doesn't run it into the 3 s limit; compare with `--set stop_rel=0`; `arm_gyro=1` (another candidate) arms on rotation alone instead of the whole energy: on the first sessions it armed sooner after a pickup (median 1.0 s instead of 2.4 s) for 2 more false spells; `--search rules` varies `aim_at_onset`, `pitch_min`, `pitch_max`, `ready_min` and `ready_max`. It ranks settings by casts caught, minus 3 per false spell, 1 per positioning move and ½ per cast caught in two pieces; ties go to the smallest change. The best settings are then shown in detail.

A detection the wand's normalizer would reject (too little tip movement) isn't counted, since it never reaches the recognizer. That check needs the PC normalizer (`.\test\run_host_tests.ps1`); without it every detection counts.

**Before changing the firmware:** a few sessions from one person can make several settings look equally good. Record more people, on different days, standing and sitting, then change the `#define`s in `gesture_task.cpp` and `FIRMWARE` in `detector.py` together. For the ready limits, also check where the six spells start and end: a band the old sessions favour can block a spell that starts low (every spell since spell list 3 starts at the bottom of its shape, pointing forward) or a cast straight after another that ended high ([spell_detection_design.md §7](../docs/spell_detection_design.md#7-positioning-moves)).

Needs `numpy`.
