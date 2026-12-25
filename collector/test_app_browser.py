"""End-to-end test of the participant app in a real browser, with a simulated wand.

Runs the server in-process, connects a fake wand (streams readings, follows
the stream lease, sends a capture shaped like whatever spell the app asks
for, and now and then something else), and drives the app in headless
Microsoft Edge like a right-handed participant using the keyboard: sign in,
new person, tutorial, wand check, lessons, then Stop and save. Checks the
browser logged no errors and that the session's files hold the steps,
captures and answers, including each kind of question (docs/data_collection.md
§4.4) and an undone answer.

Needs Playwright (pip install playwright) and Microsoft Edge (or set
WAND_TEST_BROWSER=chromium after "playwright install chromium").

    python collector/test_app_browser.py [answers]    # default 40 answers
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
HOUSE = [[-1, -1], [-1, 0.3], [0, 1], [1, 0.3], [1, -1], [-1, -1]]  # Looks like no spell
STROKE_UP = [[0, -1], [0, 1]]  # Raising the wand into position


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
        self.singles = 0  # Single-spell casts (not pairs)
        self.held, self.holds = False, 0  # The app holds the light yellow

    async def run(self, http: ClientSession, base_ws: str):
        self.ws = await http.ws_connect(base_ws + "/wand", headers={"Authorization": f"Bearer {TOKEN}"})
        await self.ws.send_str(json.dumps({"type": "hello", "device_id": "fake_wand", "firmware": "test",
                                           "status": {"battery": 88, "cal_accuracy": 3, "rssi": -50}}))
        asyncio.create_task(self._records())
        async for msg in self.ws:
            cmd = json.loads(msg.data)
            if cmd.get("cmd") == "stream":
                self.streaming = cmd["seconds"] > 0
            elif cmd.get("cmd") == "hold_light":
                self.held = cmd["seconds"] > 0
                self.holds += self.held

    async def _records(self):
        while not self.ws.closed:
            await asyncio.sleep(0.1)
            if self.streaming:
                batch = b""
                for _ in range(10):
                    self.t_us += 10_000
                    batch += REC.pack(self.t_us, self.t_us, *[0.0] * 10, 0.05, 3, self.stability, 0, self.state)
                await self.ws.send_bytes(batch)

    async def cast(self, spell_id, single=False):
        """Casts spell_id, except on some single casts: the 3rd hits the wand's
        time limit (the app must reject it), the 5th is another spell (it must
        ask what happened), the 7th comes after a move into position (it must
        still find the spell), and the 9th looks like no spell (it must replay it)."""
        self.casts += 1
        self.singles += single
        n = self.singles if single else 0
        if n == 7:
            await self._capture(STROKE_UP)
            await asyncio.sleep(0.4)
        if n == 5:
            spell_id = next(s for s in SPELLS["order"] if s != spell_id)
        await self._capture(HOUSE if n == 9 else SPELLS["spells"][spell_id]["points"], cut_off=n == 3)

    async def _capture(self, points, cut_off=False):
        self.state = 2
        await asyncio.sleep(0.5)
        self.state = 1
        q = norm64(points) + np.random.normal(0, 0.05, (64, 2))
        cap = {"format": 2, "status": "ok", "cut_off": cut_off, "duration_ms": 3000 if cut_off else 900,
               "t0_us": self.t_us - 150_000, "onset_idx": 100,
               "features": [[float(x), float(z), 0.0, 0.0] for x, z in q], "raw": [[0], [100_000]]}
        await self.ws.send_str(json.dumps(cap))


async def assert_fits(page, what):
    """The screen fits the window (nothing scrolls, every answer button in view), and
    the drawings use the room: as big as the height left allows, unless the width or
    the size limit stops them. Returns the drawings' size in px."""
    m = await page.evaluate("""() => {
        const b = [...document.querySelectorAll('#choices button')].map((x) => x.getBoundingClientRect().bottom);
        const c = [...document.querySelectorAll('#screen canvas')].map((x) => x.getBoundingClientRect());
        const screen = document.getElementById('screen');
        const kids = [...screen.children].map((x) => x.getBoundingClientRect());
        const content = kids.length ? kids[kids.length - 1].bottom - kids[0].top : 0;
        return {inner: innerHeight, scroll: document.documentElement.scrollHeight, buttons: b,
                size: c.length ? Math.min(...c.map((r) => r.height)) : 0,
                across: c.length ? Math.max(...c.map((r) => r.right)) - Math.min(...c.map((r) => r.left)) : 0,
                width: screen.clientWidth, spare: screen.clientHeight - content};
    }""")
    assert m["scroll"] <= m["inner"] + 1 and all(y <= m["inner"] + 1 for y in m["buttons"]), (what, m)
    if m["size"]:
        limited = m["size"] >= 755 or m["across"] >= m["width"] - 80
        assert limited or m["spare"] < 80, (f"{what}: drawings {m['size']:.0f} px with "
                                            f"{m['spare']:.0f} px to spare", m)
    return m["size"]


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

        answers, last_cast_prompt, shots, results, undone, case_b = 0, None, 0, 0, False, 0
        seen_titles, stars_shot, pair_shot = [], False, False
        light_problems, cast_early, told_early = set(), False, False
        for _ in range(2000):
            await asyncio.sleep(0.15)
            say = " ".join(await page.locator("#screen .say").all_inner_texts())
            # Once, cast while a guided spell is still being shown: it mustn't count
            shown = re.match(r"This is (.+?)\.", say)
            if shown and wand.held and not cast_early:
                cast_early = True
                await wand._capture(SPELLS["spells"][NAME_TO_ID[shown.group(1)]]["points"])
                continue
            told_early = told_early or "Good practice!" in say
            m = re.search(r"Go! (.+?), then (.+?)\.", say) or re.search(r"Cast (.+?)!", say)
            if m and say != last_cast_prompt:
                last_cast_prompt = say
                if wand.held:
                    light_problems.add("a cast was asked for with the light still held yellow")
                for name in m.groups():
                    await wand.cast(NAME_TO_ID[name], single=len(m.groups()) == 1)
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
            if buttons[0].startswith("Saved"):
                # "Saved ✓ Undo": wait it out, except undo the first answer once (U)
                if not undone:
                    undone = True
                    await page.keyboard.press("u")
                continue
            question = buttons[0].startswith(("Yes, a good", "I moved", "I cast it wrong"))
            if question and not wand.held:
                light_problems.add("the light wasn't held yellow while a cast was judged")
            if question:
                await assert_fits(page, buttons[0])
            if buttons[0].startswith("Yes, both good") and not pair_shot:
                # Two in a row: both spells drawn above what the wand saw of each
                pair_shot = True
                captions = await page.locator("figcaption").all_inner_texts()
                spells = sorted(c for c in captions if c != "What the wand saw")
                assert len(captions) == 4 and spells[0].startswith("1. ") and spells[1].startswith("2. "), captions
                for w, ht in ((1280, 800), (420, 860), (1280, 620)):
                    await page.set_viewport_size({"width": w, "height": ht})
                    await page.wait_for_timeout(150)
                    print(f"pair at {w}x{ht}: drawings {await assert_fits(page, f'pair at {w}x{ht}'):.0f} px")
                    await page.screenshot(path=str(Path(tempfile.gettempdir()) / f"wand_app_pair_{w}x{ht}.png"))
                await page.set_viewport_size({"width": 1280, "height": 800})
                await page.wait_for_timeout(150)
            if question and shots < 6:
                await page.screenshot(path=str(Path(tempfile.gettempdir()) / f"wand_app_{shots}.png"))
                shots += 1
            # Right-handed keys by button: D (1st), S (2nd), A (3rd), W (4th). "Was that a good X?":
            # yes, but "I messed it up" on the 2nd, "It caught me moving into position too"
            # on the 3rd and "Not sure" on the 4th.
            # "That looked like Y": "the wand got it wrong" (W, 4th).
            key = "d"
            if buttons[0].startswith("Yes, a good"):
                results += 1
                key = {2: "s", 3: "a", 4: "w"}.get(results, "d")
            elif buttons[0].startswith("I moved"):
                key = "w"
                assert len(buttons) == 4 and "wrong" in buttons[1], buttons
                # Case B labels every drawing: the spell asked for, the capture, the look-alike
                captions = await page.locator("figcaption").all_inner_texts()
                assert len(captions) == 3 and captions[0].startswith("Asked for: ") \
                    and captions[1] == "What the wand saw" and captions[2].startswith("Looks like: "), captions
                case_b += 1
                if case_b == 1:
                    await page.screenshot(path=str(Path(tempfile.gettempdir()) / "wand_app_case_b.png"))
                    # The whole screen fits narrow, portrait and short windows too
                    for w, ht in ((600, 900), (420, 860), (1280, 620), (2200, 1270)):
                        await page.set_viewport_size({"width": w, "height": ht})
                        await page.wait_for_timeout(150)
                        size = await assert_fits(page, f"case B at {w}x{ht}")
                        print(f"case B at {w}x{ht}: drawings {size:.0f} px")
                        await page.screenshot(path=str(Path(tempfile.gettempdir()) / f"wand_app_case_b_{w}x{ht}.png"))
                    await page.set_viewport_size({"width": 1280, "height": 800})
                    await page.wait_for_timeout(150)
            await page.keyboard.press(key)
            answers += 1
            if buttons[0].startswith("Yes, a good") and key == "d" and not stars_shot and undone:
                # Stars fly to the counter once the undo window closes (rewards.js)
                stars_shot = True
                await page.wait_for_selector(".flying-star", state="attached", timeout=6000)
                await page.wait_for_timeout(450)
                await page.screenshot(path=str(Path(tempfile.gettempdir()) / "wand_app_stars.png"))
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
    judged = [e for e in events if e["type"] == "judgement"]
    judgements = [e["value"] for e in judged]
    sims = [e["similarity"] for e in judged if e.get("case") == "A" and e["value"] == "good"]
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
    problems = list(errors) + sorted(light_problems)
    if wand.held or not wand.holds:
        problems.append(f"light held {wand.holds} times, still held at the end: {wand.held}")
    early = [e for e in events if e["type"] == "early_cast" and e.get("spell_like")]
    if not cast_early or not told_early or not early:
        problems.append(f"early cast: made {cast_early}, person told {told_early}, logged {len(early)}")
    elif any(c in [e.get("capture") for e in judged] for e in early for c in e["captures"]):
        problems.append("a cast made on yellow was judged")
    if meta.get("end_reason") != "completed":
        problems.append(f"session ended as {meta.get('end_reason')}")
    if person["progress"]["counts"].get("still") != 3:
        problems.append("the stillness warm-up didn't run 3 times")
    if not judgements or not types.get("capture"):
        problems.append("no casts were judged")
    if sims and max(sims) > 0.3:
        problems.append(f"a cast shaped like its spell scored {max(sims)} (expected < 0.3)")
    for value in ("good", "my_error", "unsure", "wand_error", "with_positioning"):
        if value not in judgements:
            problems.append(f"no '{value}' answer was recorded")
    cases = {e.get("case") for e in judged}
    if not {"A", "B", "C"} <= cases:
        problems.append(f"questions asked: {sorted(c for c in cases if c)} (expected A, B and C)")
    if not any(e.get("others") for e in judged):
        problems.append("the move into position before a cast wasn't kept with its judgement")
    if not types.get("judgement_undo"):
        problems.append("undoing an answer wasn't logged")
    if not meta.get("health", {}).get("to_review"):
        problems.append("no answers were marked for review")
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
    asyncio.run(main(int(sys.argv[1]) if len(sys.argv) > 1 else 40))
