# spell_vocabulary.py — Screening Spell Shapes

[tools/spell_vocabulary.py](spell_vocabulary.py) · [tools/spell_candidates.json](spell_candidates.json) · [All tools](README.md)

The wand only sees the path its tip draws, so a spell is only as good as it is different from the other spells and from the motions people make anyway. This tool measures that, before anyone records a spell. It chose the six spells in use; the reasoning and results are in [spell_detection_design.md §8](../docs/spell_detection_design.md#8-spell-vocabulary).

## Usage

```bash
python tools/spell_vocabulary.py                                       # the spells in use, against each other
python tools/spell_vocabulary.py data/sessions/*/*                     # ...and against recorded motions
python tools/spell_vocabulary.py --candidates --best 6 data/sessions/*/*
```

| Option | Meaning |
| :--- | :--- |
| `sessions` | Data-collection session folders (wildcards allowed). Every capture in them that wasn't a cast of a given spell counts as a motion that spell must not look like: moving into position, handling, failed attempts, other spells |
| `--candidates` | Also screen the shapes in `tools/spell_candidates.json` |
| `--best N` | List the N shapes most different from each other |
| `--max-close K` | `--best` leaves out shapes with more than K recorded motions within 0.3 (default 2) |
| `--exclude SHAPE ...` | `--best` leaves these out too, e.g. ones the vocabulary rules rule out |

## What it reports

For each shape (`*` marks the spells in use):

| Column | Meaning |
| :--- | :--- |
| `<0.3`, `<0.45` | Recorded motions this close to the shape |
| `nearest` | The closest recorded motion |
| `most like (whole)` | The other shape it is most like: the same way round, reversed or mirrored |
| `most like (in part)` | The closest case of one shape looking like a piece of another, which a capture split at a pause produces |

**Distances** are the participant app's ([collector/static/spells.js](../collector/static/spells.js) `pathDistance`): 64 points evenly spaced along the path, centred and scaled to an RMS radius of 1, then the mean point distance at the best alignment. 0 is the same path. Good casts in the first sessions sat 0.02–0.56 from their own spell, so shapes closer than about 0.4 risk being confused.

**The rules** it checks: no spell may be another spell reversed or mirrored, a piece of another, or a common handling motion. It doesn't check the newest rule (spell list 3, [§8](../docs/spell_detection_design.md#8-spell-vocabulary)): a spell starts where the wand points when it's ready and goes up or around from there. Check that by eye: the shape's first point should be at or near its bottom (dipping no more than about 15 % of its height below it), and its first stroke must not go straight up, which is what raising the wand into position looks like.

## Adding a candidate

`spell_candidates.json` holds 25 more shapes from *A beginner's guide to wand motions*, transcribed by eye, in the same format as the spells in [spells.json](../collector/static/spells.json): points with x to the caster's right and z up, joined by straight lines, starting at the dot. To try a new spell, add it there, rerun with `--candidates`, and look at its row. To adopt it, move it into `spells.json` and follow the steps in that file's note (the firmware's `GestureType` must match; the `spell_list` host test checks it).

Needs `numpy`.
