"""Wands, browsers and the sessions that join them.

A wand connects to /wand and stays connected while it is awake. A browser
starts a session for a person on a wand; while the session lasts the server
keeps the wand streaming with a lease (a "stream" command every
LEASE_RENEW_S that lasts LEASE_S), so a wand whose server goes away stops
streaming and sleeps again. Everything the wand sends during a session goes
into the session's files; the browser gets a live summary.

The browser can also ask for the wand's light to be held yellow ("hold") while
the person isn't meant to cast. That goes to the wand as a "hold_light" command
on the same kind of lease, and into the session's files as "light_hold".
"""

from __future__ import annotations

import asyncio
import json
import logging
import struct
import time

from aiohttp import web

from store import DEVICE_ID_RE, Session, Store

log = logging.getLogger("collector.hub")

RECORD = struct.Struct("<qq11f4B")  # main/raw_stream.h
assert RECORD.size == 64
STATE_NAMES = {0: "settling", 1: "armed", 2: "active", 3: "completing", 4: "cooldown"}

LEASE_S = 30
LEASE_RENEW_S = 10
ORPHAN_S = 10 * 60  # A session with no browser for this long ends ("abandoned")
LIVE_INTERVAL_S = 0.1  # Live wand updates to browsers, at most this often
GAP_US = 15_000  # A step between readings longer than this counts readings as lost
# The wand's lowest free internal RAM since boot (status "ram_min"). Below this the link
# and the sending of captures start to fail: in 2.4.6 it reached 2.8 KB and the link
# dropped whenever a session started streaming (2.4.0 ran at 23.5 KB).
LOW_RAM_BYTES = 15_000

# Events a browser may log (docs/data_collection.md §9). The server logs the rest itself.
BROWSER_EVENTS = {"step", "prompt", "judgement", "judgement_undo", "reward", "menu", "pc_detection", "early_cast",
                  "answer", "note"}


class WandConn:
    def __init__(self, ws: web.WebSocketResponse, device_id: str, hello: dict):
        self.ws = ws
        self.device_id = device_id
        self.hello = hello
        self.status: dict = hello.get("status") or {}
        self.connected_at = time.time()
        self.state: int | None = None
        self.stability: int | None = None  # BNO08x stability classifier: 1 = on a table, 2 stationary, 4 motion
        self.energy = 0.0
        self.streaming = False
        self.last_live = 0.0
        self.low_ram_logged = False

    def low_ram(self) -> bool:
        ram_min = self.status.get("ram_min")
        return isinstance(ram_min, int) and ram_min < LOW_RAM_BYTES

    def summary(self) -> dict:
        return {
            "device_id": self.device_id,
            "connected": True,
            "firmware": self.hello.get("firmware"),
            "status": self.status,
            "state": STATE_NAMES.get(self.state) if self.state is not None else None,
            "energy": round(self.energy, 3),
            "stability": self.stability,
            "streaming": self.streaming,
            "low_ram": self.low_ram(),
        }

    async def send(self, obj: dict) -> None:
        if not self.ws.closed:
            await self.ws.send_str(json.dumps(obj))


class LiveSession:
    """A session in progress: its files, its wand and the browsers watching."""

    def __init__(self, hub: "Hub", session: Session, person_id: str, device_id: str):
        self.hub = hub
        self.session = session
        self.person_id = person_id
        self.device_id = device_id
        self.browsers: set[web.WebSocketResponse] = set()
        self.orphaned_at: float | None = None
        self.health = {"records": 0, "lost_readings": 0, "dropped_by_wand": 0, "captures": 0, "wand_disconnects": 0,
                       "to_review": 0}  # Judgements to check by hand before training (docs/data_collection.md §4.3)
        self.last_judgement_review = False  # What an undo takes back
        self.last_t_us: int | None = None  # Last reading saved, across wand reconnects
        self.hold = False  # The wand's light is held yellow
        self.task = asyncio.create_task(self._lease_loop())

    @property
    def id(self) -> str:
        return self.session.id

    async def _lease_loop(self) -> None:
        try:
            while True:
                wand = self.hub.wands.get(self.device_id)
                if wand:
                    try:
                        await wand.send({"cmd": "stream", "seconds": LEASE_S})
                        if self.hold:
                            await wand.send({"cmd": "hold_light", "seconds": LEASE_S})
                    except ConnectionError:
                        pass
                if not self.browsers:
                    self.orphaned_at = self.orphaned_at or time.monotonic()
                    if time.monotonic() - self.orphaned_at > ORPHAN_S:
                        await self.hub.end_session(self, "abandoned")
                        return
                else:
                    self.orphaned_at = None
                await asyncio.sleep(LEASE_RENEW_S)
        except asyncio.CancelledError:
            pass

    async def set_hold(self, on: bool) -> None:
        """Holds the wand's light yellow, or lets it show ready again."""
        if on == self.hold or self.session.closed:
            return
        self.hold = on
        self.session.event("light_hold", on=on)
        await self.send_hold()

    async def send_hold(self) -> None:
        wand = self.hub.wands.get(self.device_id)
        if wand:
            try:
                await wand.send({"cmd": "hold_light", "seconds": LEASE_S if self.hold else 0})
            except ConnectionError:
                pass

    async def broadcast(self, obj: dict) -> None:
        text = json.dumps(obj)
        for b in list(self.browsers):
            if b.closed:
                self.browsers.discard(b)
                continue
            try:
                await b.send_str(text)
            except ConnectionError:
                self.browsers.discard(b)


class Hub:
    def __init__(self, store: Store, app_version: str):
        self.store = store
        self.app_version = app_version
        self.wands: dict[str, WandConn] = {}
        self.sessions: dict[str, LiveSession] = {}  # by session id
        self.lobby: set[web.WebSocketResponse] = set()  # browsers without a session

    # ---- lookups ---------------------------------------------------------

    def session_for_wand(self, device_id: str) -> LiveSession | None:
        return next((s for s in self.sessions.values() if s.device_id == device_id), None)

    def wand_list(self) -> list[dict]:
        out = []
        for w in self.wands.values():
            s = w.summary()
            live = self.session_for_wand(w.device_id)
            s["busy"] = bool(live)
            if live:
                s["person"] = self.store.people.get(live.person_id, {}).get("name")
            out.append(s)
        return out

    async def notify_lobby(self) -> None:
        text = json.dumps({"type": "wands", "wands": self.wand_list()})
        for b in list(self.lobby):
            try:
                await b.send_str(text)
            except ConnectionError:
                self.lobby.discard(b)

    # ---- sessions --------------------------------------------------------

    async def start_session(self, person_id: str, device_id: str | None, app_info: dict) -> LiveSession:
        if device_id is None:
            free = [d for d in self.wands if not self.session_for_wand(d)]
            if not self.wands:
                raise ValueError("No wand is connected")
            if not free:
                raise ValueError("That wand is already in a session" if len(self.wands) == 1 else "Every wand is in a session")
            if len(free) > 1:
                raise ValueError("Choose a wand")
            device_id = free[0]
        if device_id not in self.wands:
            raise ValueError("That wand isn't connected")
        if self.session_for_wand(device_id):
            raise ValueError("That wand is already in a session")
        wand = self.wands[device_id]
        session = self.store.new_session(
            person_id,
            {
                "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "server_version": self.app_version,
                "app": app_info,
                "device_id": device_id,
                "wand_hello": wand.hello,
            },
        )
        live = LiveSession(self, session, person_id, device_id)
        self.sessions[session.id] = live
        session.event("session_start", person=person_id, device_id=device_id)
        log.info("Session %s started for %s on %s", session.id, person_id, device_id)
        await self.notify_lobby()
        return live

    async def end_session(self, live: LiveSession, reason: str) -> None:
        if live.session.closed:
            return
        await live.set_hold(False)
        live.session.event("session_end", reason=reason, health=live.health)
        live.session.update_meta(ended=time.strftime("%Y-%m-%dT%H:%M:%S%z"), end_reason=reason, health=live.health)
        live.session.close()
        self.sessions.pop(live.id, None)
        if live.task is not asyncio.current_task():
            live.task.cancel()
        wand = self.wands.get(live.device_id)
        if wand:
            try:
                await wand.send({"cmd": "stream", "seconds": 0})
            except ConnectionError:
                pass
        await live.broadcast({"type": "session_ended", "session": live.id, "reason": reason})
        for b in live.browsers:
            self.lobby.add(b)
        live.browsers.clear()
        log.info("Session %s ended (%s): %s", live.id, reason, live.health)
        await self.notify_lobby()

    async def shutdown(self) -> None:
        for live in list(self.sessions.values()):
            await self.end_session(live, "server_stopped")

    # ---- wand link -------------------------------------------------------

    async def wand_connected(self, ws: web.WebSocketResponse, hello: dict) -> WandConn | None:
        device_id = hello.get("device_id")
        if not isinstance(device_id, str) or not DEVICE_ID_RE.match(device_id):
            return None
        old = self.wands.get(device_id)
        if old and not old.ws.closed:
            await old.ws.close(message=b"replaced")
        wand = WandConn(ws, device_id, hello)
        self.wands[device_id] = wand
        live = self.session_for_wand(device_id)
        if live:
            live.session.event("wand_connected", hello=hello)
            await wand.send({"cmd": "stream", "seconds": LEASE_S})
            if live.hold:
                await live.send_hold()
        log.info("Wand %s connected (firmware %s)", device_id, hello.get("firmware"))
        self._check_ram(wand, live)
        await self.notify_lobby()
        return wand

    def _check_ram(self, wand: WandConn, live: "LiveSession | None") -> None:
        """Log once per connection when the wand runs short of internal RAM (LOW_RAM_BYTES)."""
        if wand.low_ram_logged or not wand.low_ram():
            return
        wand.low_ram_logged = True
        log.warning("Wand %s is short of internal RAM: %s bytes free, lowest %s (firmware %s)", wand.device_id,
                    wand.status.get("ram_free"), wand.status.get("ram_min"), wand.hello.get("firmware"))
        if live:
            live.session.event("wand_low_ram", ram_free=wand.status.get("ram_free"),
                               ram_min=wand.status.get("ram_min"))

    async def wand_disconnected(self, wand: WandConn) -> None:
        if self.wands.get(wand.device_id) is wand:
            del self.wands[wand.device_id]
            live = self.session_for_wand(wand.device_id)
            if live:
                live.health["wand_disconnects"] += 1
                live.session.event("wand_disconnected")
                await live.broadcast({"type": "wand", "wand": {"device_id": wand.device_id, "connected": False}})
            log.info("Wand %s disconnected", wand.device_id)
            await self.notify_lobby()

    async def wand_records(self, wand: WandConn, data: bytes) -> None:
        usable = len(data) - len(data) % RECORD.size
        if usable != len(data):
            log.warning("Wand %s sent %d stray bytes", wand.device_id, len(data) - usable)
        if not usable:
            return
        live = self.session_for_wand(wand.device_id)
        wand.streaming = True  # Also after a reconnect, before the wand says so again
        count = usable // RECORD.size
        last_now_us = 0
        for rec in RECORD.iter_unpack(data[:usable]):
            t_us, now_us = rec[0], rec[1]
            energy, state = rec[12], rec[16]
            wand.stability = rec[14]
            last_now_us = now_us
            if live:
                # Counted per session, so a gap across a wand reconnect counts too. A wand
                # restart starts its clock again (t_us goes back): not a gap.
                if live.last_t_us is not None and t_us - live.last_t_us > GAP_US:
                    live.health["lost_readings"] += round((t_us - live.last_t_us) / 10_000) - 1
                live.last_t_us = t_us
            if state != wand.state:
                if live:
                    live.session.event(
                        "wand_state", state=STATE_NAMES.get(state, state), t_us=t_us, wand_now_us=now_us
                    )
                wand.state = state
            wand.energy = energy
        if live:
            live.session.stream_batch(data[:usable], count, last_now_us)
            live.health["records"] += count
            now = time.monotonic()
            if now - wand.last_live >= LIVE_INTERVAL_S:
                wand.last_live = now
                await live.broadcast({"type": "wand", "wand": wand.summary()})

    async def wand_text(self, wand: WandConn, text: str) -> None:
        try:
            msg = json.loads(text)
        except ValueError:
            log.warning("Wand %s sent text that isn't JSON", wand.device_id)
            return
        if not isinstance(msg, dict):
            return
        live = self.session_for_wand(wand.device_id)
        if msg.get("format") == 2:  # A capture (docs/training_and_deployment.md)
            await self._capture(wand, live, text, msg)
        elif msg.get("type") == "status":
            wand.status = {k: v for k, v in msg.items() if k != "type"}
            self._check_ram(wand, live)
            if live:
                await live.broadcast({"type": "wand", "wand": wand.summary()})
            await self.notify_lobby()
        elif msg.get("type") == "stream":
            wand.streaming = bool(msg.get("on"))
            if live:
                if not wand.streaming:
                    live.health["dropped_by_wand"] += int(msg.get("dropped") or 0)
                live.session.event("wand_stream", on=wand.streaming, dropped=msg.get("dropped"))

        elif msg.get("type") == "hello":
            wand.hello = msg
            if live:
                live.session.event("wand_hello", hello=msg)

    async def _capture(self, wand: WandConn, live: LiveSession | None, text: str, msg: dict) -> None:
        if not live:
            path = self.store.save_unassigned_capture(wand.device_id, text)
            log.info("Capture from %s outside a session: %s", wand.device_id, path)
            return
        name = live.session.capture(text)
        live.health["captures"] += 1
        raw = msg.get("raw") or []
        t0 = msg.get("t0_us") or 0
        info = {
            "file": name,
            "status": msg.get("status"),
            "cut_off": bool(msg.get("cut_off")),  # hit the wand's time limit: the end may be missing
            "duration_ms": msg.get("duration_ms"),
            "t0_us": t0,
            "t_end_us": t0 + (raw[-1][0] if raw else 0),
            "onset_idx": msg.get("onset_idx"),
        }
        live.session.event("capture", **info)
        features = msg.get("features")
        drawing = [[round(r[0], 4), round(r[1], 4)] for r in features] if features else None
        await live.broadcast({"type": "capture", **info, "drawing": drawing})

    # ---- browsers --------------------------------------------------------

    def _session_msg(self, live: LiveSession) -> dict:
        person = self.store.people.get(live.person_id, {})
        return {
            "type": "session",
            "session": live.id,
            "wand": live.device_id,
            "person": {"id": live.person_id, "name": person.get("name"), "hand": person.get("hand")},
        }

    async def browser_message(self, ws: web.WebSocketResponse, msg: dict, current: LiveSession | None):
        """Handle one browser message; returns the browser's session afterwards."""
        op = msg.get("op")
        if op == "hello":
            await ws.send_str(json.dumps({"type": "wands", "wands": self.wand_list()}))
            return current
        if op == "start":
            if current:
                raise ValueError("A session is already running")
            person = msg.get("person")
            if person not in self.store.people:
                raise ValueError("Unknown person")
            app_info = msg.get("app") if isinstance(msg.get("app"), dict) else {}
            live = await self.start_session(person, msg.get("wand"), app_info)
            self.lobby.discard(ws)
            live.browsers.add(ws)
            await ws.send_str(json.dumps(self._session_msg(live)))
            wand = self.wands.get(live.device_id)
            if wand:
                await ws.send_str(json.dumps({"type": "wand", "wand": wand.summary()}))
            return live
        if op == "resume":
            live = self.sessions.get(msg.get("session"))
            if not live:
                await ws.send_str(json.dumps({"type": "session_ended", "session": msg.get("session"), "reason": "gone"}))
                return current
            self.lobby.discard(ws)
            live.browsers.add(ws)
            live.session.event("browser_resumed")
            await ws.send_str(json.dumps(self._session_msg(live)))
            return live
        if op == "event":
            if not current:
                raise ValueError("No session")
            ev = msg.get("event")
            if not isinstance(ev, dict) or ev.get("type") not in BROWSER_EVENTS:
                raise ValueError("Unknown event")
            fields = {k: v for k, v in ev.items() if k not in ("type", "t")}
            current.session.event(ev["type"], bt=msg.get("bt"), **fields)
            if ev["type"] == "judgement":
                current.last_judgement_review = bool(fields.get("review"))
                current.health["to_review"] += current.last_judgement_review
            elif ev["type"] == "judgement_undo":
                current.health["to_review"] -= current.last_judgement_review
                current.last_judgement_review = False
            return current
        if op == "hold":
            if not current:
                raise ValueError("No session")
            await current.set_hold(bool(msg.get("on")))
            return current
        if op == "end":
            if current:
                reason = msg.get("reason") if msg.get("reason") in ("completed", "stopped") else "stopped"
                await self.end_session(current, reason)
            return None
        raise ValueError("Unknown request")

    async def browser_left(self, ws: web.WebSocketResponse, current: LiveSession | None) -> None:
        self.lobby.discard(ws)
        if current:
            current.browsers.discard(ws)
            if not current.session.closed:
                current.session.event("browser_left")
                if not current.browsers:
                    await current.set_hold(False)  # Nobody is left to release it
