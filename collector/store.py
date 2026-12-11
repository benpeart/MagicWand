"""Session files for the data-collection server (docs/data_collection.md §9).

Everything is written the moment it happens: events and stream records are
appended and flushed, so a crash loses at most what was in flight.

    <data>/sessions/
      people.json
      <person-id>/<session-id>/
        session.json  events.jsonl  stream.bin  stream_index.jsonl  captures/NNNN.json
    <data>/unassigned/<device-id>/<date>/   captures that arrived outside a session
"""

from __future__ import annotations

import json
import os
import re
import secrets
import shutil
import time
import unicodedata
from pathlib import Path

PERSON_ID_RE = re.compile(r"^[a-z0-9-]{1,48}$")
SESSION_ID_RE = re.compile(r"^\d{8}-\d{6}(-\d+)?$")
DEVICE_ID_RE = re.compile(r"^[a-z0-9_-]{1,32}$")

AGE_GROUPS = ("child", "teen", "adult", "60+")
HANDS = ("right", "left")


def _write_json_atomic(path: Path, obj) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=1, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def clean_name(name) -> str | None:
    """A display name: 1-40 printable characters, inner whitespace collapsed."""
    if not isinstance(name, str):
        return None
    name = " ".join(name.split())
    if not 1 <= len(name) <= 40:
        return None
    if any(unicodedata.category(c).startswith("C") for c in name):
        return None
    return name


def _slug(name: str) -> str:
    ascii_name = unicodedata.normalize("NFKD", name).encode("ascii", "ignore").decode()
    slug = re.sub(r"[^a-z0-9]+", "-", ascii_name.lower()).strip("-")
    return slug[:24] or "person"


class Session:
    """One person's session: its folder and open files."""

    def __init__(self, folder: Path, meta: dict):
        self.folder = folder
        self.id = folder.name
        self.meta = meta
        (folder / "captures").mkdir(parents=True, exist_ok=True)
        _write_json_atomic(folder / "session.json", meta)
        self._events = open(folder / "events.jsonl", "a", encoding="utf-8")
        self._stream = open(folder / "stream.bin", "ab")
        self._index = open(folder / "stream_index.jsonl", "a", encoding="utf-8")
        self.captures = len(list((folder / "captures").glob("*.json")))
        self.records = self._stream.tell() // 64
        self.closed = False

    def event(self, type_: str, **fields) -> dict:
        rec = {"t": round(time.time(), 4), "type": type_, **fields}
        if not self.closed:
            self._events.write(json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n")
            self._events.flush()
        return rec

    def stream_batch(self, data: bytes, count: int, last_now_us: int) -> None:
        if self.closed:
            return
        off = self._stream.tell()
        self._stream.write(data)
        self._stream.flush()
        self._index.write(
            json.dumps({"t": round(time.time(), 4), "off": off, "n": count, "wand_now_us": last_now_us}) + "\n"
        )
        self._index.flush()
        self.records += count

    def capture(self, text: str) -> str:
        self.captures += 1
        name = f"{self.captures:04d}.json"
        with open(self.folder / "captures" / name, "w", encoding="utf-8") as f:
            f.write(text)
        return name

    def update_meta(self, **fields) -> None:
        self.meta.update(fields)
        _write_json_atomic(self.folder / "session.json", self.meta)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        for f in (self._events, self._stream, self._index):
            f.close()


class Store:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.sessions_dir = self.root / "sessions"
        self.sessions_dir.mkdir(parents=True, exist_ok=True)
        (self.root / "unassigned").mkdir(exist_ok=True)
        self.people_path = self.sessions_dir / "people.json"
        if self.people_path.exists():
            self.people: dict = json.loads(self.people_path.read_text(encoding="utf-8"))
        else:
            self.people = {}

    # ---- people ----------------------------------------------------------

    def _save_people(self) -> None:
        _write_json_atomic(self.people_path, self.people)

    def public_person(self, pid: str) -> dict:
        p = self.people[pid]
        return {"id": pid, **{k: p.get(k) for k in ("name", "age_group", "hand", "points", "progress", "created")}}

    def list_people(self) -> list[dict]:
        return sorted((self.public_person(pid) for pid in self.people), key=lambda p: p["name"].lower())

    def add_person(self, name, age_group, hand) -> dict:
        name = clean_name(name)
        if name is None:
            raise ValueError("Name must be 1-40 characters")
        if age_group not in AGE_GROUPS and age_group is not None:
            raise ValueError("Unknown age group")
        if hand not in HANDS:
            raise ValueError("Casting hand must be right or left")
        if any(p["name"].casefold() == name.casefold() for p in self.people.values()):
            raise ValueError("Someone already has that name")
        pid = f"{_slug(name)}-{secrets.token_hex(2)}"
        while pid in self.people:
            pid = f"{_slug(name)}-{secrets.token_hex(2)}"
        self.people[pid] = {
            "name": name,
            "age_group": age_group,
            "hand": hand,
            "points": 0,
            "progress": {},
            "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
        }
        self._save_people()
        return self.public_person(pid)

    def update_person(self, pid: str, **fields) -> dict:
        if pid not in self.people:
            raise KeyError(pid)
        p = self.people[pid]
        if "progress" in fields:
            if not isinstance(fields["progress"], dict) or len(json.dumps(fields["progress"])) > 64_000:
                raise ValueError("Bad progress")
            p["progress"] = fields["progress"]
        if "points" in fields:
            if not isinstance(fields["points"], int) or not 0 <= fields["points"] < 1_000_000:
                raise ValueError("Bad points")
            p["points"] = fields["points"]
        if "hand" in fields:
            if fields["hand"] not in HANDS:
                raise ValueError("Casting hand must be right or left")
            p["hand"] = fields["hand"]
        if "age_group" in fields:
            if fields["age_group"] not in AGE_GROUPS and fields["age_group"] is not None:
                raise ValueError("Unknown age group")
            p["age_group"] = fields["age_group"]
        self._save_people()
        return self.public_person(pid)

    def delete_person(self, pid: str) -> None:
        if not PERSON_ID_RE.match(pid) or pid not in self.people:
            raise KeyError(pid)
        folder = self.sessions_dir / pid
        if folder.exists():
            shutil.rmtree(folder)
        del self.people[pid]
        self._save_people()

    # ---- sessions --------------------------------------------------------

    def new_session(self, pid: str, meta: dict) -> Session:
        if not PERSON_ID_RE.match(pid) or pid not in self.people:
            raise KeyError(pid)
        base = time.strftime("%Y%m%d-%H%M%S")
        folder = self.sessions_dir / pid / base
        n = 1
        while folder.exists():
            n += 1
            folder = self.sessions_dir / pid / f"{base}-{n}"
        folder.mkdir(parents=True)
        return Session(folder, {"person": pid, "session": folder.name, **meta})

    def list_sessions(self, pid: str) -> list[dict]:
        folder = self.sessions_dir / pid
        if not PERSON_ID_RE.match(pid) or not folder.is_dir():
            return []
        out = []
        for d in sorted(folder.iterdir()):
            if not (d.is_dir() and SESSION_ID_RE.match(d.name)):
                continue
            try:
                meta = json.loads((d / "session.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                meta = {}
            out.append(
                {
                    "id": d.name,
                    "started": meta.get("started"),
                    "ended": meta.get("ended"),
                    "end_reason": meta.get("end_reason"),
                    "health": meta.get("health", {}),
                    "captures": len(list((d / "captures").glob("*.json"))),
                    "stream_bytes": (d / "stream.bin").stat().st_size if (d / "stream.bin").exists() else 0,
                }
            )
        return out

    def save_unassigned_capture(self, device_id: str, text: str) -> Path:
        folder = self.root / "unassigned" / device_id / time.strftime("%Y%m%d")
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{time.strftime('%H%M%S')}-{secrets.token_hex(2)}.json"
        path.write_text(text, encoding="utf-8")
        return path
