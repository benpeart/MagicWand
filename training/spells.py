"""
spells.py

The wand's spell list, read from collector/static/spells.json, the one place
it is defined (the participant app draws its shapes from the same file).

    CLASS_ORDER    the model's classes: "negative" (class 0, not a spell),
                   then the spells in GestureType order (main/data_types.h)
    RETIRED        spells recorded earlier and dropped; their casts train
                   as "negative"
    LABELS         every label a capture may have (CLASS_ORDER + RETIRED)

test/test_spell_list_host.cpp checks that GestureType matches.
"""

import json
from pathlib import Path

SPELLS_JSON = Path(__file__).resolve().parent.parent / "collector" / "static" / "spells.json"
NEGATIVE = "negative"


def _load() -> dict:
    with SPELLS_JSON.open(encoding="utf-8") as f:
        return json.load(f)


_DATA = _load()
SPELLS = list(_DATA["order"])
CLASS_ORDER = [NEGATIVE] + SPELLS
RETIRED = list(_DATA.get("retired", {}).get("spells", []))
LABELS = CLASS_ORDER + RETIRED


def display_name(label: str) -> str:
    """The spell's name as people write it ("Expecto Patronum")."""
    spell = _DATA["spells"].get(label)
    return spell["name"] if spell else label.replace("_", " ").title()


def class_index(label: str) -> int:
    """The model class a capture labelled `label` trains as: retired spells
    are examples of motions that are not spells. Raises KeyError if unknown."""
    if label in RETIRED:
        return 0
    if label in CLASS_ORDER:
        return CLASS_ORDER.index(label)
    raise KeyError(label)
