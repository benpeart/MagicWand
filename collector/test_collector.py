"""Tests for the data-collection server: sign-in, the wand link, sessions and files.

    python collector/test_collector.py
"""

import asyncio
import io
import json
import struct
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from aiohttp import WSMsgType  # noqa: E402
from aiohttp.test_utils import TestClient, TestServer  # noqa: E402

import server  # noqa: E402
from hub import RECORD  # noqa: E402

PASSWORD = "participant-pass"
ADMIN = "admin-password-1"
TOKEN = "t" * 32
HELLO = {"type": "hello", "format": 1, "device_id": "magic_wand_001", "firmware": "test", "record_size": 64,
         "settings": {}, "status": {"battery": 80}}


def record(t_us, state, energy=0.1, seq=0):
    return RECORD.pack(t_us, t_us + 500, 0.0, 0.0, 9.8, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, energy, 3, 1, seq, state)


def capture(status="ok"):
    return json.dumps({"format": 2, "status": status, "duration_ms": 640, "t0_us": 1_000_000, "onset_idx": 100,
                       "features": [[0.0, i / 64] for i in range(64)], "raw": [[0], [10_000], [20_000]]})


class CollectorTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        server.FAILED_SIGNIN_DELAY_S = 0
        self.tmp = tempfile.TemporaryDirectory()
        self.data = Path(self.tmp.name)
        app = server.make_app(self.data, PASSWORD, ADMIN, TOKEN, secure_cookie=False, secret=b"k" * 32)
        self.client = TestClient(TestServer(app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.tmp.cleanup()

    async def sign_in(self, password=PASSWORD, nxt="/", client=None):
        c = client or self.client
        return await c.post("/login", data={"password": password, "next": nxt}, allow_redirects=False)

    async def wand(self, token=TOKEN, hello=HELLO):
        ws = await self.client.ws_connect("/wand", headers={"Authorization": f"Bearer {token}"})
        await ws.send_str(json.dumps(hello))
        return ws

    async def recv_json(self, ws, want=None, timeout=3):
        while True:
            msg = await ws.receive(timeout=timeout)
            self.assertEqual(msg.type, WSMsgType.TEXT, msg)
            data = json.loads(msg.data)
            if want is None or data.get("type") == want or data.get("cmd") == want:
                return data

    # ---- sign-in ------------------------------------------------------------

    async def test_everything_needs_sign_in(self):
        r = await self.client.get("/", allow_redirects=False)
        self.assertEqual(r.status, 303)
        self.assertTrue(r.headers["Location"].startswith("/login"))
        self.assertEqual((await self.client.get("/api/people")).status, 401)
        self.assertEqual((await self.client.get("/login")).status, 200)
        self.assertEqual((await self.client.get("/healthz")).status, 200)
        r = await self.client.get("/login")
        self.assertIn("default-src 'self'", r.headers["Content-Security-Policy"])

    async def test_participant_and_admin(self):
        r = await self.sign_in()
        self.assertEqual(r.status, 303)
        self.assertEqual(r.headers["Location"], "/")
        self.assertEqual((await self.client.get("/api/people")).status, 200)
        self.assertEqual((await self.client.get("/api/admin/overview")).status, 401)
        r = await self.client.get("/admin", allow_redirects=False)
        self.assertEqual(r.status, 303)
        # The participant password doesn't open the admin page
        r = await self.sign_in(PASSWORD, "/admin")
        self.assertIn("error=wrong", r.headers["Location"])
        r = await self.sign_in(ADMIN, "/admin")
        self.assertEqual(r.headers["Location"], "/admin")
        self.assertEqual((await self.client.get("/api/admin/overview")).status, 200)
        self.assertEqual((await self.client.get("/api/me")).status, 200)

    async def test_app_files_are_revalidated(self):
        r = await self.client.get("/static/app.js")
        self.assertEqual(r.headers["Cache-Control"], "no-cache")

    async def test_open_redirect_refused(self):
        for bad in ("//evil.example", "https://evil.example", "/\\evil"):
            r = await self.sign_in(PASSWORD, bad)
            self.assertEqual(r.headers["Location"], "/")

    async def test_tampered_cookie(self):
        await self.sign_in()
        cookie = next(c for c in self.client.session.cookie_jar if c.key == "wand_collector")
        body, sig = cookie.value.rsplit(".", 1)
        self.client.session.cookie_jar.clear()
        self.client.session.cookie_jar.update_cookies({"wand_collector": body + "." + "0" * len(sig)})
        self.assertEqual((await self.client.get("/api/people")).status, 401)
        # A participant cookie relabelled as admin fails its signature
        import base64
        data = json.loads(base64.urlsafe_b64decode(body + "=" * (-len(body) % 4)))
        data["r"] = "admin"
        body2 = base64.urlsafe_b64encode(json.dumps(data).encode()).decode().rstrip("=")
        self.client.session.cookie_jar.update_cookies({"wand_collector": body2 + "." + sig})
        self.assertEqual((await self.client.get("/api/admin/overview")).status, 401)

    async def test_lockout(self):
        for _ in range(8):
            r = await self.sign_in("wrong-password")
            self.assertIn("error=wrong", r.headers["Location"])
        r = await self.sign_in(PASSWORD)
        self.assertIn("error=locked", r.headers["Location"])

    # ---- wand link -------------------------------------------------------------

    async def test_wand_token(self):
        for headers in ({}, {"Authorization": "Bearer nope"}, {"Authorization": TOKEN}):
            r = await self.client.get("/wand", headers=headers)
            self.assertEqual(r.status, 401)
        ws = await self.wand()
        await self.sign_in(ADMIN, "/admin")
        for _ in range(20):
            d = await (await self.client.get("/api/admin/overview")).json()
            if d["wands"]:
                break
            await asyncio.sleep(0.05)
        self.assertEqual(d["wands"][0]["device_id"], "magic_wand_001")
        await ws.close()

    async def test_bad_hello(self):
        ws = await self.wand(hello={"type": "hello", "device_id": "../etc"})
        msg = await ws.receive(timeout=3)
        self.assertIn(msg.type, (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.CLOSING))

    async def test_browser_origin(self):
        await self.sign_in()
        with self.assertRaises(Exception):
            await self.client.ws_connect("/ws", headers={"Origin": "https://evil.example"})

    async def test_capture_outside_session(self):
        ws = await self.wand()
        await ws.send_str(capture())
        for _ in range(40):
            found = list((self.data / "unassigned" / "magic_wand_001").rglob("*.json"))
            if found:
                break
            await asyncio.sleep(0.05)
        self.assertEqual(len(found), 1)
        await ws.close()

    # ---- a whole session ---------------------------------------------------------

    async def test_session(self):
        await self.sign_in()
        r = await self.client.post("/api/people", json={"name": "  Luna  Lovegood ", "hand": "left", "age_group": "teen"})
        person = await r.json()
        self.assertEqual(person["name"], "Luna Lovegood")
        r = await self.client.post("/api/people", json={"name": "luna lovegood", "hand": "left"})
        self.assertEqual(r.status, 400)
        r = await self.client.post("/api/people", json={"name": "X", "hand": "up"})
        self.assertEqual(r.status, 400)

        wand = await self.wand()
        browser = await self.client.ws_connect("/ws")
        await browser.send_str(json.dumps({"op": "hello"}))
        wands = await self.recv_json(browser, "wands")
        self.assertEqual(len(wands["wands"]), 1)

        await browser.send_str(json.dumps({"op": "start", "person": person["id"], "app": {"name": "test"}}))
        started = await self.recv_json(browser, "session")
        self.assertEqual(started["person"]["name"], "Luna Lovegood")
        lease = await self.recv_json(wand, "stream")
        self.assertEqual(lease["seconds"], 30)

        # A second session on the same wand is refused
        other = await self.client.ws_connect("/ws")
        await other.send_str(json.dumps({"op": "start", "person": person["id"]}))
        self.assertEqual((await self.recv_json(other, "error"))["message"], "That wand is already in a session")
        await other.close()

        await wand.send_str(json.dumps({"type": "stream", "on": True}))
        t = 5_000_000
        batch = b"".join(record(t + i * 10_000, 1) for i in range(10))
        await wand.send_bytes(batch)
        # Two readings lost (a 30 ms step), then the detector goes active
        batch = record(t + 120_000, 2, 1.5) + record(t + 130_000, 2, 1.6)
        await wand.send_bytes(batch)
        live = await self.recv_json(browser, "wand")
        while live["wand"]["state"] is None:  # The summary sent at the start comes first
            live = await self.recv_json(browser, "wand")
        self.assertIn(live["wand"]["state"], ("armed", "active"))

        await browser.send_str(json.dumps({"op": "event", "event": {"type": "note", "text": "cast"}, "bt": 1}))
        await browser.send_str(json.dumps({"op": "event", "event": {"type": "session_end"}}))
        self.assertEqual((await self.recv_json(browser, "error"))["message"], "Unknown event")

        await wand.send_str(capture())
        cap = await self.recv_json(browser, "capture")
        self.assertEqual(cap["status"], "ok")
        self.assertEqual(len(cap["drawing"]), 64)
        self.assertEqual(cap["t_end_us"], 1_020_000)

        await wand.send_str(json.dumps({"type": "status", "battery": 77, "cal_accuracy": 3, "rssi": -60,
                                        "ram_free": 30_000, "ram_min": 25_000}))
        self.assertFalse((await self.recv_json(browser, "wand"))["wand"]["low_ram"])
        await wand.send_str(json.dumps({"type": "status", "battery": 77, "ram_free": 10_391, "ram_min": 2_811}))
        self.assertTrue((await self.recv_json(browser, "wand"))["wand"]["low_ram"])
        await wand.send_str(json.dumps({"type": "status", "battery": 77, "ram_free": 10_000, "ram_min": 2_700}))
        await wand.send_str(json.dumps({"type": "stream", "on": False, "dropped": 2}))

        await browser.send_str(json.dumps({"op": "end", "reason": "completed"}))
        ended = await self.recv_json(browser, "session_ended")
        self.assertEqual(ended["reason"], "completed")
        stop = await self.recv_json(wand, "stream")
        self.assertEqual(stop["seconds"], 0)

        folder = self.data / "sessions" / person["id"] / started["session"]
        meta = json.loads((folder / "session.json").read_text())
        self.assertEqual(meta["end_reason"], "completed")
        self.assertEqual(meta["health"]["records"], 12)
        self.assertEqual(meta["health"]["lost_readings"], 2)
        self.assertEqual(meta["health"]["dropped_by_wand"], 2)
        self.assertEqual(meta["health"]["captures"], 1)
        self.assertEqual(meta["wand_hello"]["device_id"], "magic_wand_001")
        self.assertEqual((folder / "stream.bin").stat().st_size, 12 * 64)
        index = [json.loads(line) for line in (folder / "stream_index.jsonl").read_text().splitlines()]
        self.assertEqual([i["off"] for i in index], [0, 640])
        self.assertEqual(index[1]["wand_now_us"], t + 130_000 + 500)
        events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
        types = [e["type"] for e in events]
        self.assertEqual(types[0], "session_start")
        self.assertEqual(types[-1], "session_end")
        for t_ in ("wand_stream", "wand_state", "note", "capture"):
            self.assertIn(t_, types)
        self.assertEqual(types.count("wand_low_ram"), 1)  # Once per connection
        states = [e["state"] for e in events if e["type"] == "wand_state"]
        self.assertEqual(states, ["armed", "active"])
        self.assertTrue((folder / "captures" / "0001.json").exists())

        # Progress is saved with the person
        r = await self.client.patch(f"/api/people/{person['id']}", json={"progress": {"alohomora": 3}, "points": 5})
        self.assertEqual((await r.json())["points"], 5)

        # Admin: download, then delete
        await self.sign_in(ADMIN, "/admin")
        r = await self.client.get("/api/admin/download")
        self.assertEqual(r.status, 200)
        names = zipfile.ZipFile(io.BytesIO(await r.read())).namelist()
        self.assertIn(f"sessions/{person['id']}/{started['session']}/stream.bin", names)
        self.assertFalse(any(".cookie_secret" in n for n in names))
        r = await self.client.delete(f"/api/admin/people/{person['id']}")
        self.assertEqual(r.status, 200)
        self.assertFalse((self.data / "sessions" / person["id"]).exists())

        await browser.close()
        await wand.close()

    async def test_light_hold(self):
        await self.sign_in()
        person = await (await self.client.post("/api/people", json={"name": "Ginny", "hand": "right"})).json()
        wand = await self.wand()
        browser = await self.client.ws_connect("/ws")
        await browser.send_str(json.dumps({"op": "hold", "on": True}))
        self.assertEqual((await self.recv_json(browser, "error"))["message"], "No session")
        await browser.send_str(json.dumps({"op": "start", "person": person["id"]}))
        started = await self.recv_json(browser, "session")

        async def held():
            return (await self.recv_json(wand, "hold_light"))["seconds"]

        await browser.send_str(json.dumps({"op": "hold", "on": True}))
        self.assertEqual(await held(), 30)
        await browser.send_str(json.dumps({"op": "hold", "on": False}))
        self.assertEqual(await held(), 0)
        # A wand that reconnects mid-session is told again
        await browser.send_str(json.dumps({"op": "hold", "on": True}))
        self.assertEqual(await held(), 30)
        await wand.close()
        while (await self.recv_json(browser, "wand"))["wand"].get("connected", True):
            pass
        wand = await self.wand()
        self.assertEqual(await held(), 30)
        # Nobody left to release it: the server does
        await browser.close()
        self.assertEqual(await held(), 0)
        # Ending a session releases it too
        browser = await self.client.ws_connect("/ws")
        await browser.send_str(json.dumps({"op": "resume", "session": started["session"]}))
        await self.recv_json(browser, "session")
        await browser.send_str(json.dumps({"op": "hold", "on": True}))
        self.assertEqual(await held(), 30)
        await browser.send_str(json.dumps({"op": "event", "event": {"type": "early_cast", "captures": []}}))
        await browser.send_str(json.dumps({"op": "end"}))
        self.assertEqual(await held(), 0)
        await self.recv_json(browser, "session_ended")

        folder = self.data / "sessions" / person["id"] / started["session"]
        events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
        self.assertEqual([e["on"] for e in events if e["type"] == "light_hold"],
                         [True, False, True, False, True, False])
        self.assertIn("early_cast", [e["type"] for e in events])
        await browser.close()
        await wand.close()

    async def test_wand_reconnects_mid_session(self):
        await self.sign_in()
        person = await (await self.client.post("/api/people", json={"name": "Neville", "hand": "right"})).json()
        wand = await self.wand()
        browser = await self.client.ws_connect("/ws")
        await browser.send_str(json.dumps({"op": "hello"}))
        await self.recv_json(browser, "wands")
        await browser.send_str(json.dumps({"op": "start", "person": person["id"]}))
        started = await self.recv_json(browser, "session")
        await self.recv_json(wand, "stream")
        await wand.send_bytes(b"".join(record(1_000_000 + i * 10_000, 1) for i in range(5)))
        await wand.close()
        while (await self.recv_json(browser, "wand"))["wand"]["connected"]:
            pass
        wand = await self.wand()
        lease = await self.recv_json(wand, "stream")  # The lease starts again at once
        self.assertEqual(lease["seconds"], 30)
        # Readings resume 1 s after the last ones: 99 lost across the reconnect
        await wand.send_bytes(b"".join(record(2_040_000 + i * 10_000, 1) for i in range(5)))
        # The browser reloads and resumes
        await browser.close()
        browser = await self.client.ws_connect("/ws")
        await browser.send_str(json.dumps({"op": "resume", "session": started["session"]}))
        self.assertEqual((await self.recv_json(browser, "session"))["session"], started["session"])
        await browser.send_str(json.dumps({"op": "end"}))
        await self.recv_json(browser, "session_ended")
        folder = self.data / "sessions" / person["id"] / started["session"]
        types = [json.loads(line)["type"] for line in (folder / "events.jsonl").read_text().splitlines()]
        for t_ in ("wand_disconnected", "wand_connected", "browser_left", "browser_resumed", "session_end"):
            self.assertIn(t_, types)
        health = json.loads((folder / "session.json").read_text())["health"]
        self.assertEqual(health["lost_readings"], 99)
        self.assertEqual(health["records"], 10)
        await browser.close()
        await wand.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
