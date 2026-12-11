"""End-to-end test of the participant app in a real browser, with a simulated wand.

Runs the server in-process, connects a fake wand (streams readings, follows
the stream lease, sends a capture shaped like whatever spell the app asks
for), and drives the app in headless Microsoft Edge like a right-handed
participant using the keyboard: sign in, new person, tutorial, wand check,
lessons, then Stop and save. Checks the browser logged no errors and that the
session's files hold the steps, captures and answers.

Needs Playwright (pip install playwright) and Microsoft Edge (or set
WAND_TEST_BROWSER=chromium after "playwright install chromium").

    python collector/test_app_browser.py [answers]    # default 30 answers
"""

import asyncio
import json
import os
import re
import struct
import sys
import tempfile
from pathlib import Path

import numpy as np
from aiohttp import ClientSession, web
from playwright.async_api import async_playwright

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import server  # noqa: E402

PASSWORD, ADMIN, TOKEN = "participant-pass", "admin-password-1", "t" * 32
REC = struct.Struct("<qq11f4B")
SPELLS = json.loads((HERE / "static" / "spells.json").read_text(encoding="utf-8"))
NAME_TO_ID = {v["name"]: k for k, v in SPELLS["spells"].items()}


def norm64(pts):
    p = np.asarray(pts, float)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    t = np.linspace(0, s[-1], 64)
    q = np.c_[np.interp(t, s, p[:, 0]), np.interp(t, s, p[:, 1])]
    q -= q.mean(0)
    return q / np.sqrt((q ** 2).sum(1).mean())


class FakeWand:
    def __init__(self):
        self.state, self.stability, self.t_us, self.streaming, self.casts = 1, 2, 1_000_000, False, 0

    async def run(self, http: ClientSession, base_ws: str):
        self.ws = await http.ws_connect(base_ws + "/wand", headers={"Authorization": f"Bearer {TOKEN}"})
        await self.ws.send_str(json.dumps({"type": "hello", "device_id": "fake_wand", "firmware": "test",
                                           "status": {"battery": 88, "cal_accuracy": 3, "rssi": -50}}))
        asyncio.create_task(self._records())
        async for msg in self.ws:
            cmd = json.loads(msg.data)
            if cmd.get("cmd") == "stream":
                self.streaming = cmd["seconds"] > 0

    async def _records(self):
        while not self.ws.closed:
            await asyncio.sleep(0.1)
            if self.streaming:
                batch = b""
                for _ in range(10):
                    self.t_us += 10_000
                    batch += REC.pack(self.t_us, self.t_us, *[0.0] * 10, 0.05, 3, self.stability, 0, self.state)
                await self.ws.send_bytes(batch)

    async def cast(self, spell_id):
        self.casts += 1
        self.state = 2
        await asyncio.sleep(0.5)
        self.state = 1
        q = norm64(SPELLS["spells"][spell_id]["points"]) + np.random.normal(0, 0.05, (64, 2))
        cut_off = self.casts == 3  # the 3rd cast hits the wand's time limit: the app must reject it
        cap = {"format": 2, "status": "ok", "cut_off": cut_off, "duration_ms": 3000 if cut_off else 900,
               "t0_us": self.t_us - 150_000, "onset_idx": 100,
               "features": [[float(x), float(z), 0.0, 0.0] for x, z in q], "raw": [[0], [100_000]]}
        await self.ws.send_str(json.dumps(cap))


async def main(answers_wanted: int):
    server.FAILED_SIGNIN_DELAY_S = 0
    tmp = tempfile.TemporaryDirectory()
    data = Path(tmp.name)
    app = server.make_app(data, PASSWORD, ADMIN, TOKEN, secure_cookie=False, secret=b"k" * 32)
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    port = site._server.sockets[0].getsockname()[1]
    base = f"http://127.0.0.1:{port}"

    errors = []
    async with ClientSession() as http, async_playwright() as pw:
        wand = FakeWand()
        asyncio.create_task(wand.run(http, f"ws://127.0.0.1:{port}"))
        kind = os.environ.get("WAND_TEST_BROWSER", "msedge")
        browser = await (pw.chromium.launch(channel="msedge") if kind == "msedge" else pw.chromium.launch())
        page = await browser.new_page(viewport={"width": 1280, "height": 800})
        page.on("pageerror", lambda e: errors.append(f"page error: {e}"))
        page.on("console", lambda m: m.type == "error" and errors.append(f"console: {m.text}"))
        page.on("response", lambda r: r.status >= 400 and errors.append(f"HTTP {r.status} {r.url}"))
        await page.add_init_script("localStorage.setItem('speech', 'off')")

        await page.goto(base + "/")
        await page.fill("#password", PASSWORD)
        await page.click("button[type=submit]")
        await page.click("text=I'm new")
        await page.fill("#name", "Browser Test")
        await page.click("text=✋ Right")
        await page.click("text=Adult")
        await page.click("button[type=submit]")

        answers, last_cast_prompt, shots, results = 0, None, 0, 0
        seen_titles = []
        for _ in range(2000):
            await asyncio.sleep(0.15)
            say = " ".join(await page.locator("#screen .say").all_inner_texts())
            m = re.search(r"Go! (.+?), then (.+?)\.", say) or re.search(r"Cast (.+?)!", say)
            if m and say != last_cast_prompt:
                last_cast_prompt = say
                for name in m.groups():
                    await wand.cast(NAME_TO_ID[name])
                    await asyncio.sleep(0.8)
                continue
            buttons = await page.locator("#choices button").all_inner_texts()
            if not buttons:
                continue
            last_cast_prompt = None
            title = " ".join(await page.locator("#screen .title").all_inner_texts())
            seen_titles.append(title)
            if await page.locator(".leds").count():
                await page.screenshot(path=str(Path(tempfile.gettempdir()) / "wand_app_leds.png"))
            if shots < 6 and any(b.startswith("Good") for b in buttons):
                await page.screenshot(path=str(Path(tempfile.gettempdir()) / f"wand_app_{shots}.png"))
                shots += 1
            # Right-handed keys: Good (D), but The wand messed up (A) on the 2nd result and I messed up (S) on the 4th
            key = "d"
            if any(b.startswith("Good") for b in buttons):
                results += 1
                key = {2: "a", 4: "s"}.get(results, "d")
            await page.keyboard.press(key)
            answers += 1
            if answers >= answers_wanted:
                break

        # Stop from the menu, answer the wrap-up questions, finish
        await page.keyboard.press("Escape")
        await page.click("#m-stop")
        for _ in range(3):
            await page.wait_for_selector("#choices button", timeout=10000)
            if await page.locator("#choices button", has_text="Finish").count():
                break
            await page.locator("#choices button").first.click()
            await asyncio.sleep(0.3)
        await page.wait_for_selector("text=Finish", timeout=10000)
        await page.screenshot(path=str(Path(tempfile.gettempdir()) / "wand_app_end.png"))
        await page.click("text=Finish")
        await page.wait_for_selector("text=Who are you?", timeout=10000)
        await browser.close()

    await runner.cleanup()

    # ---- what the session recorded -------------------------------------------------
    people = json.loads((data / "sessions" / "people.json").read_text(encoding="utf-8"))
    pid, person = next(iter(people.items()))
    sessions = list((data / "sessions" / pid).iterdir())
    events = [json.loads(line) for line in (sessions[0] / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    types = {}
    for e in events:
        types[e["type"]] = types.get(e["type"], 0) + 1
    judgements = [e["value"] for e in events if e["type"] == "judgement"]
    sims = [e["similarity"] for e in events if e["type"] == "judgement" and "similarity" in e]
    tasks = [e["task"] for e in events if e["type"] == "step" and e.get("phase") == "start"]
    meta = json.loads((sessions[0] / "session.json").read_text(encoding="utf-8"))

    print(f"answers {answers}, wand casts {wand.casts}")
    print("event types:", types)
    print("tasks:", " ".join(tasks))
    print("judgements:", judgements)
    print("similarity of casts to their spell (lower = closer):", sims)
    print("progress:", json.dumps(person["progress"]["counts"]), "points", person["points"])
    print("session end:", meta.get("end_reason"), meta.get("health"))
    print("screenshots in", tempfile.gettempdir(), "(wand_app_*.png)")
    problems = list(errors)
    if meta.get("end_reason") != "completed":
        problems.append(f"session ended as {meta.get('end_reason')}")
    if person["progress"]["counts"].get("still") != 3:
        problems.append("the stillness warm-up didn't run 3 times")
    if not judgements or not types.get("capture"):
        problems.append("no casts were judged")
    if sims and max(sims) > 0.3:
        problems.append(f"a cast shaped like its spell scored {max(sims)} (expected < 0.3)")
    if "wand_error" not in judgements or "my_error" not in judgements:
        problems.append("The wand messed up or I messed up (A, S keys) wasn't recorded")
    counts, badges = person["progress"]["counts"], set(person["progress"].get("badges", []))
    earned = {k.split(":")[1] for k, n in counts.items() if k.endswith(":memory") and n >= 3}
    if badges != earned:
        problems.append(f"saved badges {sorted(badges)} don't match the saved counts {sorted(earned)}")
    stars = sum(e.get("points", 0) for e in events if e["type"] == "reward")
    if person["points"] != stars:
        problems.append(f"saved {person['points']} stars but the session awarded {stars}")
    if not any(e["type"] == "judgement" and e.get("status") == "cut_off" for e in events):
        problems.append("a cast cut off by the time limit wasn't rejected")
    if types.get("answer", 0) < 3:
        problems.append("wrap-up answers missing")
    tmp.cleanup()
    if problems:
        print("PROBLEMS:\n  " + "\n  ".join(problems))
        sys.exit(1)
    print("OK")


if __name__ == "__main__":
    asyncio.run(main(int(sys.argv[1]) if len(sys.argv) > 1 else 30))
