// Magic Wand Academy: the guided, self-service participant app
// (docs/data_collection.md §4-7). The server records the wand's stream and
// captures for the whole session; this app guides the person and logs every
// step, prompt and answer into the same session, so the recordings can be
// labelled afterwards.

import { loadSpells, recentre, pathDistance, similarityHint, drawPath, animatePath } from "./spells.js";
import * as C from "./curriculum.js";
import { unlockAudio, chime, say, setSpeech, speechOn } from "./sound.js";
import { celebrate, showTotal } from "./rewards.js";

const APP_VERSION = 3; // 2: the wand's light is held yellow until the app is listening; 3: "I cast it wrong", gentler prompts
const SESSION_SUGGEST_MIN = 15;
const READY_HINT_MS = 6000; // Moving the wand while answering takes a few seconds to settle
const PRACTICE_MENTION_MS = 5000; // A cast this shortly before "Cast!" may have been meant as the real one
const CAST_WAIT_MS = 20000; // Nobody is rushed once the light turns green
const MAX_ATTEMPTS = 4;
const REST_END_MS = 1500; // A cast is over once the wand has rested this long after a capture
const MAX_COLLECT_MS = 30000;
const UNDO_MS = 2500; // How long "Saved ✓ Undo" shows after an answer
// Distances between a cast and a spell's shape (spells.js pathDistance; the
// spells are at least 0.5 apart). Within MATCH_DIST a cast looks like that
// spell; within SURE_DIST, "I messed it up" contradicts the drawing.
const MATCH_DIST = 0.45;
const SURE_DIST = 0.2;

const $ = (id) => document.getElementById(id);

// ---- small helpers ----------------------------------------------------------

function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (v !== false && v != null) el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of children.flat()) if (c != null) el.append(c.nodeType ? c : document.createTextNode(String(c)));
  return el;
}

// A drawing. Its pixels are fixed and sharp at any size fitDrawings() shows it at;
// line widths scale with them (spells.js drawPath).
const CANVAS_PX = 800;
function canvas(cls) {
  return h("canvas", { class: cls, width: CANVAS_PX, height: CANVAS_PX });
}

function show(...children) {
  $("screen").replaceChildren(...children.filter((c) => c != null));
  fitDrawings();
}

// Sizes the drawings to the room left once the header, the rest of the screen and
// the answer buttons are laid out, so a screen always fits the window without
// scrolling. Drawings side by side share the width. Runs again whenever the
// window, the screen or the buttons change size.
const FITTED = new Set(["big", "mid", "third"]); // drawing classes (one, two, three across)
const FIT_MAX_PX = 760; // a little under CANVAS_PX, so a drawing is never blown up
function fitDrawings() {
  const screen = $("screen");
  const cs = [...screen.querySelectorAll("canvas")].filter((c) => FITTED.has(c.className));
  if (!cs.length) return;
  for (const c of cs) c.style.width = c.style.height = "0px";
  const st = getComputedStyle(screen);
  const px = (v) => parseFloat(v) || 0;
  const kids = [...screen.children];
  const used = document.querySelector(".bar").offsetHeight + $("banner").offsetHeight + $("choices").offsetHeight +
    px(st.paddingTop) + px(st.paddingBottom) + px(st.rowGap) * (kids.length - 1) +
    kids.reduce((n, k) => n + k.offsetHeight, 0);
  const rowOf = (c) => c.closest(".compare, .pair") || c;
  const rows = [...new Set(cs.map(rowOf))];
  const tall = (window.innerHeight - used - 4) / rows.length;
  const width = screen.clientWidth - px(st.paddingLeft) - px(st.paddingRight);
  for (const row of rows) {
    const inRow = cs.filter((c) => rowOf(c) === row);
    const gap = row.tagName === "CANVAS" ? 0 : px(getComputedStyle(row).columnGap);
    const wide = (width - gap * (inRow.length - 1)) / inRow.length;
    for (const c of inRow) {
      const size = Math.max(60, Math.floor(Math.min(tall, wide, FIT_MAX_PX)));
      c.style.width = c.style.height = `${size}px`;
    }
  }
}


// ---- state ------------------------------------------------------------------

const S = {
  spells: null,
  people: [],
  person: null,
  progress: null,
  points: 0,
  sessionId: sessionStorage.getItem("session"),
  wand: null,
  started: 0,
  pointsAtStart: 0,
  badgesNew: [],
  scratch: null, // this session's scheduler state
  suggested: false,
  holding: false, // the wand's light is held yellow
  early: null, // captures that arrive while it is, before a cast is asked for
};

// ---- events: wand updates, captures, button presses ---------------------------

class Interrupt extends Error {
  constructor(reason) { super(reason); this.reason = reason; }
}

const waiters = new Set();
let pendingInterrupt = null; // A menu choice made while nothing was waiting: the next wait takes it

function emit(type, data) {
  for (const w of [...waiters]) {
    if (w.types.includes(type) && (!w.filter || w.filter(data))) {
      waiters.delete(w);
      clearTimeout(w.timer);
      w.resolve({ type, data });
    }
  }
}

// Waits for one of the event types (optionally matching filter); {type:"timeout"} after timeout ms.
function next(types, { timeout = 0, filter = null } = {}) {
  return new Promise((resolve, reject) => {
    if (pendingInterrupt) {
      const reason = pendingInterrupt;
      pendingInterrupt = null;
      return reject(new Interrupt(reason));
    }
    const w = { types, filter, resolve, reject };
    if (timeout) w.timer = setTimeout(() => { waiters.delete(w); resolve({ type: "timeout" }); }, timeout);
    waiters.add(w);
  });
}

function interrupt(reason) {
  if (!waiters.size) { pendingInterrupt = reason; return; }
  for (const w of [...waiters]) {
    waiters.delete(w);
    clearTimeout(w.timer);
    w.reject(new Interrupt(reason));
  }
}

// ---- server link ------------------------------------------------------------

let ws = null;
let onWands = null; // A screen showing the wand list
function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

function log(type, fields = {}) {
  send({ op: "event", event: { type, ...fields }, bt: Date.now() });
}

function connect() {
  return new Promise((resolve) => {
    ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
    ws.onopen = () => {
      send({ op: "hello" });
      if (S.sessionId) send({ op: "resume", session: S.sessionId });
      if (S.sessionId && S.holding) send({ op: "hold", on: true }); // The server let go when the link dropped
      resolve();
    };
    ws.onclose = () => {
      banner("Lost the connection to the server. Reconnecting…");
      setTimeout(() => connect().then(() => banner(null)), 2000);
    };
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      if (m.type === "wands") {
        if (!S.sessionId) S.wand = m.wands.find((w) => !w.busy) || m.wands[0] || null;
        if (onWands) onWands(m.wands);
        emit("wands", m.wands);
      } else if (m.type === "wand") {
        S.wand = m.wand;
        wandBanner();
        emit("wand", m.wand);
      } else if (m.type === "capture") {
        if (S.early) S.early.push({ ...m, at: Date.now() });
        emit("capture", m);
      } else if (m.type === "session") {
        S.sessionId = m.session;
        sessionStorage.setItem("session", m.session);
        emit("session", m);
      } else if (m.type === "session_ended") {
        const wasMine = S.sessionId === m.session;
        S.sessionId = null;
        sessionStorage.removeItem("session");
        emit("session_ended", m);
        if (wasMine && m.reason !== "completed" && m.reason !== "stopped") interrupt("ended");
      } else if (m.type === "error") {
        emit("error", m);
      }
    };
  });
}

async function api(path, opts = {}) {
  const r = await fetch(path, { headers: { "Content-Type": "application/json" }, ...opts });
  if (r.status === 401) { location.href = "/login?next=/"; throw new Error("signed out"); }
  const body = await r.json();
  if (!r.ok) throw new Error(body.error || r.statusText);
  return body;
}

async function saveProgress() {
  if (!S.person) return;
  try {
    await api(`/api/people/${encodeURIComponent(S.person.id)}`, {
      method: "PATCH",
      body: JSON.stringify({ progress: S.progress, points: S.points }),
    });
  } catch (e) {
    banner("Couldn't save progress: " + e.message);
  }
}

// ---- banner, stars, header ----------------------------------------------------

function banner(text) {
  $("banner").textContent = text || "";
  $("banner").hidden = !text;
}

function wandBanner() {
  if (!S.sessionId || !S.wand) return;
  if (S.wand.connected === false) banner("The wand isn't connected. Pick it up to wake it.");
  else if ((S.wand.status || {}).battery != null && S.wand.status.battery < 15) banner("The wand's battery is low. Ask for help to charge it.");
  else if (S.wand.low_ram) banner("The wand is short of memory, so spells may not send. Ask for help.");
  else banner(null);
}

// Words of praise shown under "+1 star", by why the stars were earned. The
// same for every answer: praising "good" more would tempt people to call every
// cast good (docs/data_collection.md §7).
const PRAISE = {
  attempt: ["Thanks! Every try teaches the wand.", "That helps the wand learn.", "Honest answers help most!", "Keep it up!",
    "Great effort!", "Wonderful wandwork!"],
  still: ["Rock steady!", "Nice and still!"],
  task: ["Thank you!", "Nicely done!", "That helps too!"],
  "came back": ["Welcome back!"],
  graduated: ["You graduated!"],
};
const pick = (list) => list[Math.floor(Math.random() * list.length)];

// Adds stars (saved with the person) and celebrates them: they fly to the counter.
function addPoints(n, why, praise = null) {
  S.points += n;
  log("reward", { points: n, why, total: S.points });
  let sub = praise || (PRAISE[why] ? pick(PRAISE[why]) : null);
  if (!sub && why.startsWith("finished ")) {
    const what = why.slice(9);
    sub = S.spells.spells[what] ? `You finished ${S.spells.spells[what].name}!` : "You finished a whole lesson!";
  }
  celebrate(n, S.points, { sub });
}

function updateHeader() {
  $("who").textContent = S.person ? S.person.name : "Magic Wand Academy";
  $("points").hidden = !S.person;
  showTotal(S.points);
  $("menu-btn").hidden = !S.sessionId;
}

setInterval(() => {
  if (!S.started) { $("clock").textContent = ""; return; }
  const s = Math.floor((Date.now() - S.started) / 1000);
  $("clock").textContent = `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`;
}, 1000);

$("speech").onclick = () => {
  setSpeech(!speechOn);
  $("speech").textContent = speechOn ? "🔊" : "🔇";
};
$("speech").textContent = speechOn ? "🔊" : "🔇";

// ---- buttons and keys ---------------------------------------------------------

// Keys on the side of the free hand (docs/data_collection.md §4.4), by button
// position: the first button, the usual answer, has the easiest key.
const KEYS = {
  right: [["d", " "], ["s"], ["a"], ["w"]], // casting right-handed: left hand free
  left: [["ArrowRight", "Enter"], ["ArrowDown"], ["ArrowLeft"], ["ArrowUp"]],
};
// Undo has keys of its own, so pressing an answer key twice can't undo the answer.
const UNDO_KEYS = ["u", "Backspace"];
const KEY_LABEL = { " ": "Space", ArrowRight: "→", ArrowLeft: "←", ArrowDown: "↓", ArrowUp: "↑", Enter: "Enter", Backspace: "⌫" };
let current = []; // the buttons shown: [{id, label, keys}]

function slotKeys(i) {
  const k = S.person ? KEYS[S.person.hand] : [[...KEYS.right[0], ...KEYS.left[0]]];
  return k[i] || [];
}

// Shows buttons and waits for one (button or key); null after timeout ms.
// Each option: {id, label, cls?, keys?}. Without keys, the i-th button gets
// the i-th key. The first button is styled as the usual answer.
async function ask(options, { timeout = 0 } = {}) {
  let slot = 0;
  current = options.map((o, i) => ({ ...o, cls: o.cls ?? (i === 0 ? "good" : ""), keys: o.keys || slotKeys(slot++) }));
  $("choices").replaceChildren(...current.map((o) => {
    const hint = S.person && o.keys.length ? o.keys.map((x) => KEY_LABEL[x] || x.toUpperCase()).join(" or ") : null;
    return h("button", { class: o.cls, onclick: () => emit("choice", o.id) },
      o.label, hint ? h("span", { class: "key" }, hint) : null);
  }));
  try {
    const ev = await next(["choice"], { timeout, filter: (id) => options.some((o) => o.id === id) });
    return ev.type === "timeout" ? null : ev.data;
  } finally {
    current = [];
    $("choices").replaceChildren();
  }
}

document.addEventListener("keydown", (e) => {
  unlockAudio();
  if (e.target.tagName === "INPUT") return;
  if (e.key === "Escape") {
    if (S.sessionId) toggleMenu();
    e.preventDefault();
    return;
  }
  if (!$("overlay").hidden) return;
  const o = current.find((x) => x.keys.includes(e.key));
  if (o) {
    e.preventDefault();
    emit("choice", o.id);
  }
});
document.addEventListener("pointerdown", unlockAudio);

// ---- menu -----------------------------------------------------------------------

function toggleMenu(open = $("overlay").hidden) {
  $("overlay").hidden = !open;
  if (open) log("menu", { action: "open" });
}
$("menu-btn").onclick = () => toggleMenu(true);
$("m-resume").onclick = () => { toggleMenu(false); log("menu", { action: "resume" }); };
$("m-skip").onclick = () => { toggleMenu(false); log("menu", { action: "skip" }); interrupt("skip"); };
$("m-stop").onclick = () => { toggleMenu(false); log("menu", { action: "stop" }); interrupt("stop"); };

// ---- prompts ----------------------------------------------------------------------

// Shows and speaks a prompt, logging it. Doesn't wait for the speech to finish.
function prompt(el, text) {
  el.textContent = text;
  log("prompt", { text });
  return say(text);
}

// ---- the wand -----------------------------------------------------------------------

// Armed (held still) and not lying on a surface (the IMU's stability classifier: 1 = on a table).
const armed = () => S.wand && S.wand.connected !== false && S.wand.state === "armed" && S.wand.stability !== 1;

// Waits until the wand is connected and its detector is armed (held still),
// nudging the person only if it takes a while: the wand is often still moving
// from answering the last question.
async function waitArmed(text, hintEl) {
  let nudged = false;
  while (!armed()) {
    const ev = await next(["wand"], { timeout: READY_HINT_MS, filter: () => armed() });
    if (ev.type === "timeout" && !nudged) {
      nudged = true;
      prompt(hintEl, S.wand && S.wand.connected === false ? "The wand is asleep. Pick it up to wake it."
        : S.wand && S.wand.stability === 1 ? "Pick up the wand and hold it still, pointing forward."
          : "Hold the wand still for a moment, pointing forward.");
    }
  }
  if (hintEl) hintEl.textContent = "";
}

// A pause the menu can interrupt.
const pause = (ms) => next([], { timeout: ms });

// Holds the wand's light yellow (on), or lets it turn green. The person has one
// thing to watch: green means the app is listening. Only the light changes; the
// wand arms and captures as usual, so armed() still tells when it is ready.
function holdLight(on) {
  if (!on) S.early = null;
  if (S.holding === on) return;
  S.holding = on;
  send({ op: "hold", on });
}

// Lets the light turn green for a cast at these spells, once the wand is ready.
// Casts made while it was yellow don't count: people often trace the shape while
// it is shown. True if one of the asked spells was cast just now, so the person
// should be told that the real one is still to come.
async function release(spells, task, attempt, hintEl) {
  await waitArmed(null, hintEl);
  const caps = S.early || [];
  const asked = caps.filter(usable).map(compare).filter((c) => spells.some((s) => c.dist(s) < MATCH_DIST));
  const early = asked.length > 0;
  if (caps.length) log("early_cast", { task: task.id, attempt, spell_like: early, captures: caps.map((c) => c.file) });
  holdLight(false);
  return asked.some((c) => Date.now() - c.capture.at < PRACTICE_MENTION_MS);
}

const PRACTICE = "Good practice! Now the real one.";

// ---- tasks ------------------------------------------------------------------------

function spellOf(id) {
  return S.spells.spells[id];
}

// After "Cast!": every capture until the wand has rested REST_END_MS after the
// last one (people often move into position first, and the wand may catch that
// too), or none when nothing arrives within ms. Clicks when the wand starts and
// stops recording, so the person hears what it caught.
async function collectCasts(ms = CAST_WAIT_MS) {
  const caps = [];
  const start = Date.now();
  let deadline = start + ms;
  let sawMotion = false, wasRecording = false, lastAt = 0;
  for (;;) {
    const now = Date.now();
    const recording = !!S.wand && (S.wand.state === "active" || S.wand.state === "completing");
    const wait = now - start > MAX_COLLECT_MS ? 0
      : !caps.length ? deadline - now
        : recording ? 1000 : REST_END_MS - (now - lastAt);
    if (wait <= 0) return { caps, sawMotion };
    const ev = await next(["capture", "wand"], { timeout: wait });
    if (ev.type === "capture") {
      chime("tock");
      caps.push(ev.data);
      lastAt = Date.now();
    } else if (ev.type === "wand") {
      const rec = ev.data.state === "active" || ev.data.state === "completing";
      if (rec && !wasRecording) {
        chime("tick");
        sawMotion = true;
        lastAt = Date.now();
        if (!caps.length) deadline = Math.max(deadline, Date.now() + 5000);
      }
      wasRecording = rec;
    }
  }
}

// Captures the wand kept (not too short, too small or cut off by its time limit).
const usable = (c) => c.status === "ok" && !c.cut_off;
const round3 = (x) => Math.round(x * 1000) / 1000;

// A capture compared with every spell: its distance to each, nearest first.
function compare(capture) {
  const mine = recentre(capture.drawing);
  const dists = S.spells.order.map((id) => ({ spell: id, dist: pathDistance(mine, spellOf(id).norm) }))
    .sort((a, b) => a.dist - b.dist);
  return { capture, mine, nearest: dists[0], dist: (id) => dists.find((d) => d.spell === id).dist };
}
const minBy = (list, f) => list.reduce((a, b) => (f(b) < f(a) ? b : a));
const looksLikeASpell = (c) => c.nearest.dist < MATCH_DIST;

// Which question to ask about the captures of a cast at spell x
// (docs/data_collection.md §4.3): what the person did, not whose fault it was.
//   A  one looks most like x:              "Was that a good x?"
//   B  one looks more like another spell:  "That looked like y. What happened?"
//   C  none looks like any spell:          replay it, "What happened?"
function chooseCase(x, comps) {
  const asX = comps.filter((c) => c.nearest.spell === x && looksLikeASpell(c));
  if (asX.length) return { kase: "A", main: minBy(asX, (c) => c.dist(x)) };
  const spells = comps.filter(looksLikeASpell);
  if (spells.length) {
    const main = minBy(spells, (c) => c.nearest.dist);
    return { kase: "B", main, y: main.nearest.spell };
  }
  return { kase: "C", main: minBy(comps, (c) => c.dist(x)) };
}

// The questions, with their answers. Each answer is the label the cast gets.
// A and C also offer the move into position: people may raise or lower the wand
// to where they think the spell starts, and the wand catches that move on its
// own (C) or joined to the spell (A).
function question(kase, X, Y) {
  if (kase === "A") return [`Was that a good ${X.name}?`, [
    { id: "good", label: `Yes, a good ${X.name}` },
    { id: "my_error", label: "No, I cast it wrong" },
    { id: "with_positioning", label: "It caught me moving into position too", cls: "" },
    { id: "unsure", label: "Not sure", cls: "" },
  ]];
  if (kase === "B") return [`You were asked for ${X.name}, but that looked like ${Y.name}. What happened?`, [
    { id: "positioning", label: "I moved into position first", cls: "" }, // No answer here is the usual one
    { id: "my_error", label: `I cast ${X.name} wrong` },
    { id: "wrong_spell", label: `I cast ${Y.name} by mistake` },
    { id: "wand_error", label: `I cast ${X.name}, the wand got it wrong` },
  ]];
  return [`That didn't look like ${X.name}. What happened?`, [
    { id: "my_error", label: "I cast it wrong" },
    { id: "wand_error", label: "I cast it right, the wand missed part of it" },
    { id: "positioning", label: "I was only moving the wand", cls: "" },
    { id: "unsure", label: "Not sure", cls: "" },
  ]];
}

// Where a spell starts, for spells that start at the top or bottom of their shape.
// Since spell list 3 every spell starts at the bottom or the centre, where the
// wand points when it's ready: casting down from pointing forward is awkward, and
// people raised the wand to the top first. The wand recorded that raise: paused
// at the top, on its own, and the wand wouldn't arm up there (above the aiming
// cone), so the spell was missed; not paused, joined to the spell.
function startEnd(sp) {
  const y = sp.points[0][1];
  return y > 0.5 ? "top" : y < -0.5 ? "bottom" : null;
}
function startTip(sp) {
  const end = startEnd(sp);
  if (!end) return "Start the spell right where the wand points when the light is green. No need to move it into position first.";
  return `${sp.name} starts at the ${end}, but don't ${end === "top" ? "raise" : "lower"} the wand first. ` +
    `Start with it pointing forward, where the light turns green: that's the ${end} of the spell. Then draw ${end === "top" ? "down" : "up"} from there.`;
}

// Answers to check by hand before training: "not sure", and answers the
// drawing contradicts.
function needsReview(kase, value, distX, others) {
  return value === "unsure" ||
    (kase === "B" && value === "wand_error") ||
    (kase === "A" && value === "my_error" && distX < SURE_DIST) ||
    others.some(looksLikeASpell); // another capture looked like a spell nobody asked for
}

// Shows "Saved" with an Undo button for a moment. True if the person undid it.
async function offerUndo(task, attempt) {
  const c = await ask([{ id: "undo", label: "Saved ✓ Undo", keys: UNDO_KEYS, cls: "" }], { timeout: UNDO_MS });
  if (c !== "undo") return false;
  log("judgement_undo", { task, attempt });
  return true;
}

// Asks until an answer sticks (isn't undone); logs each. fields(value) -> the judgement.
async function judge(options, fields) {
  for (;;) {
    const value = await ask(options);
    const j = fields(value);
    log("judgement", { ...j, value });
    if (!(await offerUndo(j.task, j.attempt))) {
      addPoints(1, "attempt");
      return value;
    }
  }
}

// Shown when the wand caught nothing, or turned down everything it caught.
async function noCast(title, task, attempt, res) {
  chime("oops");
  if (!res.caps.length) {
    log("pc_detection", { task: task.id, attempt, saw_motion: res.sawMotion, note: "no capture after the cast prompt" });
    show(title, h("p", { class: "say" }, res.sawMotion
      ? "The wand saw you move, but didn't catch a spell. Let's try again."
      : "The wand didn't see a spell that time. Let's try again."));
    say("Let's try again.");
  } else {
    // The wand blinked red: too short, too small, or cut off by its time limit
    const last = res.caps[res.caps.length - 1];
    const why = last.status !== "ok" ? last.status : "cut_off";
    log("judgement", { task: task.id, attempt, value: "wand_rejected", status: why, captures: res.caps.map((c) => c.file) });
    const words = {
      too_short: ["That was a bit quick for the wand. Try a bigger, smoother cast.", "Try a bigger, smoother cast."],
      cut_off: ["That took too long, so the wand cut off the end. Try a quicker cast, and hold still when you finish.",
        "Try a quicker cast."],
    }[why] || ["That was a bit small for the wand. Try a bigger cast.", "Try a bigger cast."];
    show(title, h("p", { class: "say" }, words[0]));
    say(words[1]);
  }
  await ask([{ id: "again", label: "Try again" }]);
}

// One spell rep (guided, from memory, or free play). Returns "good" when it counts.
async function spellRep(task) {
  const sp = spellOf(task.spell);
  const kind = task.kind; // guided | memory | free
  const end = startEnd(sp);
  let coach = null; // After a move into position was caught: how to start instead
  for (let attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
    const title = h("h1", { class: "title" }, sp.name);
    const ref = canvas("big");
    const say1 = h("p", { class: "say" });
    const hint = h("p", { class: "hint" });
    const label = kind === "guided" ? "Learn" : kind === "memory" ? "From memory" : "Free play";
    show(h("p", { class: "muted" }, label), title, kind === "guided" ? ref : h("div", { class: "icon" }, "🪄"), say1, hint);

    // 1. The light stays yellow until the cast is asked for. The spell is shown
    // at once; release() waits for the wand to be ready.
    holdLight(true);
    S.early = [];
    chime("step");
    // 2. Show the spell
    const startWords = end ? ` Start with the wand pointing forward: that's the ${end} of the spell.` : "";
    if (kind === "guided") {
      // No "Watch." at the end: the animation has played long before it is read or spoken.
      const words = attempt === 1 ? `This is ${sp.name}. ${sp.path}.${startWords}` : `${sp.name} again.`;
      await Promise.all([prompt(say1, words), animatePath(ref, sp.norm, 1600, 2)]);
    } else if (kind === "memory") {
      await prompt(say1, `${sp.name}, from memory.`);
    }
    if (coach) {
      await prompt(say1, coach);
      await pause(600);
    }
    // 3. Cast
    const early = await release([task.spell], task, attempt, hint);
    chime("cast");
    prompt(say1, early ? `${PRACTICE} Cast ${sp.name}!` : `Cast ${sp.name}!`);
    hint.textContent = end ? `Start pointing forward (the ${end} of the spell), and hold still when you finish.`
      : "Hold still when you finish.";
    log("step", { phase: "cast", task: task.id, attempt });
    const res = await collectCasts();
    holdLight(true); // Yellow again while they answer
    const comps = res.caps.filter(usable).map(compare);
    if (!comps.length) {
      await noCast(title, task, attempt, res);
      continue;
    }

    // 4. What did the person do?
    const { kase, main, y } = chooseCase(task.spell, comps);
    const others = comps.filter((c) => c !== main);
    const Y = kase === "B" ? spellOf(y) : null;
    const [q, options] = question(kase, sp, Y);
    // Every drawing is labelled. In case B the other spell sits on the far side of
    // the wand's drawing, so the heading (the spell asked for) never labels it.
    const size = Y ? "third" : "mid";
    const refC = canvas(size), mineC = canvas(size), yC = Y ? canvas(size) : null;
    show(title,
      h("div", { class: "compare" },
        h("figure", {}, refC, h("figcaption", {}, Y ? `Asked for: ${sp.name}` : sp.name)),
        h("figure", {}, mineC, h("figcaption", {}, "What the wand saw")),
        Y ? h("figure", {}, yC, h("figcaption", {}, `Looks like: ${Y.name}`)) : null),
      kase === "A" ? h("p", { class: "say" }, similarityHint(main.dist(task.spell), sp.name)) : null,
      h("p", { class: "say" }, q));
    drawPath(refC, sp.norm);
    if (Y) drawPath(yC, Y.norm);
    if (kase === "C") animatePath(mineC, main.mine, 1600, 1);
    else drawPath(mineC, main.mine);
    say(q);
    const distX = main.dist(task.spell);
    const value = await judge(options, (v) => ({
      task: task.id, attempt, case: kase,
      similarity: round3(distX),
      nearest: { spell: main.nearest.spell, dist: round3(main.nearest.dist) },
      ...(v === "wrong_spell" ? { cast_spell: y } : {}),
      capture: main.capture.file,
      others: others.map((c) => ({ capture: c.capture.file, nearest: c.nearest.spell, dist: round3(c.nearest.dist) })),
      rejected: res.caps.filter((c) => !usable(c)).map((c) => c.file),
      review: needsReview(kase, v, distX, others),
    }));
    if (value === "good") return "good";
    if (value === "positioning" || value === "with_positioning") coach = startTip(sp);
  }
  return "gave_up";
}

// Two spells back to back, with only a short pause between.
async function pairRep(task) {
  const learned = S.spells.order.filter((s) => (S.progress.counts[C.guided(s)] || 0) >= C.GUIDED_REPS);
  const a = learned[Math.floor(Math.random() * learned.length)];
  let b = a;
  while (b === a) b = learned[Math.floor(Math.random() * learned.length)];
  const A = spellOf(a), B = spellOf(b);
  for (let attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
    const title = h("h1", { class: "title" }, `${A.name} → ${B.name}`);
    const say1 = h("p", { class: "say" }), hint = h("p", { class: "hint" });
    show(h("p", { class: "muted" }, "Two in a row"), title, say1, hint);
    holdLight(true);
    S.early = [];
    chime("step");
    await prompt(say1, `Cast ${A.name}, then ${B.name}, one right after the other.`);
    const early = await release([a, b], task, attempt, hint);
    chime("cast");
    prompt(say1, early ? `${PRACTICE} Go! ${A.name}, then ${B.name}.` : `Go! ${A.name}, then ${B.name}.`);
    hint.textContent = "Pause for a moment between the two, and hold still at the end.";
    log("step", { phase: "cast", task: task.id, attempt, spells: [a, b] });
    const res = await collectCasts(CAST_WAIT_MS + 4000);
    holdLight(true);
    const comps = res.caps.filter(usable).map(compare);
    if (comps.length < 2) {
      log("pc_detection", { task: task.id, attempt, captures: res.caps.map((c) => c.file), note: "fewer than two spells caught" });
      chime("oops");
      show(title, h("p", { class: "say" }, `The wand caught ${comps.length === 1 ? "only one spell" : "no spells"}. Let's try again.`));
      await ask([{ id: "again", label: "Try again" }]);
      continue;
    }
    // The first spell is the capture most like it (not the last one); the second, the
    // capture after it most like the second.
    const first = minBy(comps.slice(0, -1), (c) => c.dist(a));
    const second = minBy(comps.slice(comps.indexOf(first) + 1), (c) => c.dist(b));
    const others = comps.filter((c) => c !== first && c !== second);
    // Each spell next to what the wand saw of it, so each cast can be checked
    // against its spell: on a wide screen all four in a row; otherwise the two
    // spells on top and what the wand saw of each below, in the same columns.
    const r1 = canvas("mid"), r2 = canvas("mid"), c1 = canvas("mid"), c2 = canvas("mid");
    const fig = (c, text) => h("figure", {}, c, h("figcaption", {}, text));
    const saw = "What the wand saw";
    const drawings = innerWidth >= innerHeight * 1.3
      ? [h("div", { class: "pair pair-wide" },
          h("div", { class: "pair-group" }, fig(r1, `1. ${A.name}`), fig(c1, saw)),
          h("div", { class: "pair-group" }, fig(r2, `2. ${B.name}`), fig(c2, saw)))]
      : [h("div", { class: "pair" }, fig(r1, `1. ${A.name}`), fig(r2, `2. ${B.name}`)),
        h("div", { class: "pair" }, fig(c1, saw), fig(c2, saw))];
    show(title, ...drawings, h("p", { class: "say" }, "Were those the two spells you meant?"));
    drawPath(r1, A.norm);
    drawPath(r2, B.norm);
    drawPath(c1, first.mine);
    drawPath(c2, second.mine);
    const dists = [first.dist(a), second.dist(b)];
    const value = await judge([
      { id: "good", label: "Yes, both good" },
      { id: "my_error", label: "I messed one up" },
      { id: "wand_error", label: "The wand got one wrong" },
      { id: "unsure", label: "Not sure", cls: "" },
    ], (v) => ({
      task: task.id, attempt, spells: [a, b],
      similarity: dists.map(round3),
      captures: [first.capture.file, second.capture.file],
      others: others.map((c) => ({ capture: c.capture.file, nearest: c.nearest.spell, dist: round3(c.nearest.dist) })),
      // A "good" pair whose drawings don't look like the spells contradicts itself
      review: v === "unsure" || (v === "good" && dists.some((d) => d >= MATCH_DIST)) || others.some(looksLikeASpell),
    }));
    if (value === "good") return "good";
  }
  return "gave_up";
}

// Hold still for 5 s: how still "still" is for this person.
async function stillRep(task) {
  const say1 = h("p", { class: "say" }), hint = h("p", { class: "hint" }), count = h("div", { class: "count" }, "");
  show(h("p", { class: "muted" }, "Warm-up"), h("div", { class: "icon" }, "🧘"), say1, count, hint);
  chime("step");
  prompt(say1, "Hold the wand still, pointing forward, as if you're about to cast a spell.");
  await waitArmed(null, hint);
  log("step", { phase: "hold", task: task.id });
  for (let s = 5; s > 0; s--) {
    count.textContent = String(s);
    await pause(1000);
  }
  count.textContent = "✓";
  chime("point");
  await pause(500);
  addPoints(1, "still");
  return "good";
}

// Everyday handling, pointing and doodles: things the wand must ignore.
async function otherRep(task) {
  const it = task.item;
  const say1 = h("p", { class: "say" });
  show(h("p", { class: "muted" }, { handling: "Everyday", pointing: "Pointing", nonspell: "Not a spell" }[task.block]),
    h("div", { class: "icon" }, it.icon), say1, h("p", { class: "hint" }, "Press Done when you've finished."));
  chime("step");
  prompt(say1, it.text);
  log("step", { phase: "do", task: task.id });
  await pause(1200);
  await ask([{ id: "done", label: "Done" }]);
  addPoints(1, "task");
  return "good";
}

// ---- progress and rewards ---------------------------------------------------------

// Records a finished rep and saves it before any celebration, so stopping during the
// celebration can't lose it.
async function countDone(id) {
  const c = S.progress.counts;
  c[id] = (c[id] || 0) + 1;
  const t = C.targets(S.spells.order);
  const d = C.describe(id);
  // A spell's badge: a few good casts from memory
  const badge = d.kind === "memory" && c[id] === C.BADGE_AFTER && !S.progress.badges.includes(d.spell);
  if (badge) {
    S.progress.badges.push(d.spell);
    S.badgesNew.push(d.spell);
    log("reward", { badge: d.spell });
  }
  // Bonus for finishing a spell, or a whole block of other tasks
  if ((d.kind === "guided" || d.kind === "memory") && c[id] === t[id] &&
      [C.guided(d.spell), C.memory(d.spell)].every((x) => (c[x] || 0) >= t[x])) {
    addPoints(5, `finished ${d.spell}`);
  }
  if (d.kind === "other") {
    const ids = Object.keys(t).filter((x) => x.startsWith(d.block + ":"));
    if (c[id] === t[id] && ids.every((x) => (c[x] || 0) >= t[x])) addPoints(5, `finished ${d.block}`);
  }
  await saveProgress();
  if (badge) {
    chime("badge");
    show(h("div", { class: "icon" }, "🏅"), h("h1", { class: "title" }, `You learned ${spellOf(d.spell).name}!`));
    await say(`You learned ${spellOf(d.spell).name}!`);
    await pause(800);
  }
}

async function runTask(id) {
  const task = C.describe(id);
  log("step", { phase: "start", task: id, block: task.block, rep: (S.progress.counts[id] || 0) + 1 });
  // Tasks without a cast leave the light as the wand has it
  if (task.kind === "still" || task.kind === "other") holdLight(false);
  let result;
  try {
    if (task.kind === "still") result = await stillRep(task);
    else if (task.kind === "pair") result = await pairRep(task);
    else if (task.kind === "other") result = await otherRep(task);
    else result = await spellRep(task);
  } catch (e) {
    if (e instanceof Interrupt) {
      log("step", { phase: "end", task: id, result: e.reason });
      if (e.reason === "skip") { S.scratch.skipped.add(id); return; }
      throw e;
    }
    throw e;
  }
  log("step", { phase: "end", task: id, result });
  if (task.spell) S.scratch.lastSpell = task.spell;
  if (result === "good") await countDone(id);
  else S.scratch.skipped.add(id); // Gave up after several tries: something else for now
}

// ---- screens ----------------------------------------------------------------------

async function chooseWho() {
  S.person = null;
  updateHeader();
  S.people = (await api("/api/people")).people;
  const choice = await new Promise((resolve) => {
    const grid = h("div", { class: "grid" },
      ...S.people.map((p) => h("button", { onclick: () => resolve(p) }, p.name)),
      h("button", { class: "primary", onclick: () => resolve("new") }, "I'm new"));
    show(h("h1", { class: "title" }, "Magic Wand Academy"), h("p", { class: "say" }, "Who are you?"), grid);
  });
  return choice === "new" ? newPerson() : choice;
}

async function newPerson() {
  let hand = null, age = null;
  const err = h("p", { class: "error" });
  const name = h("input", { id: "name", maxlength: 40, autocomplete: "off", placeholder: "Your first name" });
  const seg = (opts, set) => {
    const box = h("div", { class: "seg" });
    for (const [val, text] of opts) {
      box.append(h("button", { type: "button", onclick: (e) => {
        set(val);
        for (const b of box.children) b.classList.toggle("on", b === e.currentTarget);
      } }, text));
    }
    return box;
  };
  return new Promise((resolve) => {
    const form = h("form", { class: "form panel", onsubmit: async (e) => {
      e.preventDefault();
      err.textContent = "";
      if (!hand) { err.textContent = "Which hand will you hold the wand in?"; return; }
      try {
        resolve(await api("/api/people", { method: "POST", body: JSON.stringify({ name: name.value, hand, age_group: age }) }));
      } catch (ex) { err.textContent = ex.message; }
    } },
      h("label", { for: "name" }, "Your name"), name,
      h("label", {}, "Which hand do you hold the wand in?"),
      seg([["right", "✋ Right"], ["left", "🤚 Left"]], (v) => (hand = v)),
      h("label", {}, "Age group (you can skip this)"),
      seg([["child", "Child"], ["teen", "Teen"], ["adult", "Adult"], ["60+", "60+"]], (v) => (age = v)),
      err,
      h("p", {}, h("button", { class: "primary", type: "submit" }, "Start")));
    show(h("h1", { class: "title" }, "Welcome!"), form);
    name.focus();
  });
}

function wandLines() {
  const w = S.wand;
  const s = (w && w.status) || {};
  if (!w) return { ok: false, lines: ["Waiting for the wand… pick it up to wake it."] };
  const lines = [`Wand connected${s.battery != null ? `, battery ${s.battery}%` : ""}.`];
  if (s.battery != null && s.battery < 20) lines.push("⚠️ The battery is low: ask for it to be charged soon.");
  if (s.cal_accuracy != null && s.cal_accuracy < 2) lines.push("⚠️ The wand's compass is still settling: wave it in a slow figure 8 a few times.");
  if (w.low_ram) lines.push("⚠️ The wand is short of memory, so spells may not send. Ask for help.");
  if (w.busy) return { ok: false, lines: [...lines, "Someone else is using the wand right now."] };
  return { ok: true, lines };
}

async function wandCheck() {
  const box = h("div", {});
  const render = () => box.replaceChildren(...wandLines().lines.map((l) => h("p", { class: "say" }, l)));
  show(h("div", { class: "icon" }, "🪄"), h("h1", { class: "title" }, "Wand check"), box);
  render();
  while (!wandLines().ok) {
    await next(["wands"]);
    render();
  }
  const live = (wands) => render(); // Keep the lines current while the button waits
  onWands = live;
  try {
    await ask([{ id: "go", label: "Let's go" }]);
  } finally {
    onWands = null;
  }
}

// What the wand's status lights mean (led_status.h; capture builds show them),
// each dot animated like the real thing.
function ledLegend() {
  const rows = [
    ["off", "Dark", "Asleep, or lying on the table. Pick it up."],
    ["wait", "Yellow", "Wait for green. Hold it still, pointing forward."],
    ["lowbat", "Blinking yellow", "Wait, and the wand needs charging soon."],
    ["ready", "Dim green", "Ready: cast your spell."],
    ["record", "White", "Recording. Hold still when you finish."],
    ["good", "Green flash", "Caught it!"],
    ["bad", "Two red blinks", "That one didn't count. Try again."],
  ];
  return h("div", { class: "leds" }, ...rows.map(([cls, look, meaning]) =>
    h("div", { class: "led-row" }, h("span", { class: `led led-${cls}` }), h("b", {}, look), h("span", {}, meaning))));
}

async function tutorial() {
  const keys = S.person.hand === "right"
    ? "on the left of the keyboard: D or Space for the first answer, then S, A and W for the next ones"
    : "on the right of the keyboard: → or Enter for the first answer, then ↓, ← and ↑ for the next ones";
  const undo = S.person.hand === "right" ? "U" : "Backspace";
  const cards = [
    ["🪄", "Hold the wand like a long pen, pointing forward, away from you."],
    ["✨", "Cast big, smooth spells. The wand sees the path its tip draws in the air. " +
      "Start each spell right where the wand points when the light turns green, even a spell that starts at the top or bottom of its shape: " +
      "if you move the wand into position first, the wand records that move too."],
    ["💡", "Watch the light on the wand. Yellow means wait: hold it still, pointing forward, while the screen gets ready. " +
      "Green means go: cast your spell. You can practise the shape on yellow, but only a spell cast on green counts. " +
      "It turns white while it records, and this computer clicks when it starts and stops. " +
      "Hold still when you finish: a green flash means the wand caught it, and red blinks mean try again. " +
      "If a spell ends with the wand pointing up at the ceiling or down at the floor, bring it back to pointing forward for the next one.",
      ledLegend()],
    ["⌨️", `Answer with the big buttons, or with keys ${keys}. Esc opens the menu.`],
    ["🤔", "After each cast you'll see what the wand saw, and we'll ask what you did. " +
      "If it looks like the spell, tell us if it was a good one. " +
      "If it looks like a different spell, tell us what happened: maybe you moved the wand into position first, or cast the other spell by mistake. " +
      "If it doesn't look like any spell, tell us whether you cast it wrong, the wand missed part of it, or you were only moving the wand. \"Not sure\" is always a fine answer."],
    ["↩️", `Pressed the wrong answer? Right after you answer, "Saved ✓ Undo" shows for a moment: press it, or ${undo}, to answer again.`],
    ["⭐", "Every try earns a star. There are no wrong answers: telling us honestly what went wrong helps just as much as a good cast."],
  ];
  for (const [icon, text, extra] of cards) {
    const p = h("p", { class: "say" });
    show(h("div", { class: "icon" }, icon), p, extra || null);
    prompt(p, text);
    await ask([{ id: "next", label: "Continue" }]);
  }
}

async function startSession() {
  send({
    op: "start",
    person: S.person.id,
    wand: S.wand ? S.wand.device_id : null,
    app: { name: "participant", version: APP_VERSION, curriculum: C.CURRICULUM_VERSION, spells: S.spells.version },
  });
  const ev = await next(["session", "error"], { timeout: 10000 });
  if (ev.type === "error") throw new Error(ev.data.message);
  if (ev.type === "timeout") throw new Error("The server didn't answer.");
}

async function wrapUp(reason) {
  const learned = S.spells.order.filter((s) => (S.progress.counts[C.guided(s)] || 0) >= C.GUIDED_REPS);
  const spellOpts = learned.map((s) => ({ id: s, label: spellOf(s).name }));
  const questions = [
    ["hardest", "Which spell was hardest?", [...spellOpts, { id: "none", label: "None" }]],
    ["easiest", "Which spell felt best to cast?", [...spellOpts, { id: "none", label: "None" }]],
    ["awkward", "Was anything awkward?", [
      { id: "holding", label: "Holding the wand" }, { id: "remembering", label: "Remembering the spells" },
      { id: "buttons", label: "Answering on screen" }, { id: "nothing", label: "Nothing" }]],
  ];
  if (learned.length) {
    for (const [key, q, opts] of questions) {
      const p = h("p", { class: "say" });
      show(h("h1", { class: "title" }, "Quick question"), p);
      prompt(p, q);
      const a = await ask(opts);
      log("answer", { question: key, answer: a });
    }
  }
  send({ op: "end", reason: "completed" });
  S.started = 0;
  await saveProgress(); // the stars earned by tries since the last finished rep
  const frac = C.fraction(S.progress, S.spells.order);
  const bar = h("div", { class: "progress" }, h("div", {}));
  bar.firstChild.style.width = `${Math.round(frac * 100)}%`;
  show(h("div", { class: "icon" }, S.progress.graduated ? "🎓" : "🌟"),
    h("h1", { class: "title" }, reason === "graduated" ? "You graduated!" : "Great work!"),
    h("p", { class: "say" }, `You earned ${S.points - S.pointsAtStart} stars today (${S.points} in all).`),
    S.badgesNew.length ? h("div", { class: "badges" }, ...S.badgesNew.map((b) => h("span", { class: "badge-spell" }, `🏅 ${spellOf(b).name}`))) : null,
    h("p", { class: "hint" }, `Academy progress: ${Math.round(frac * 100)}%`), bar,
    h("p", { class: "say" }, S.progress.graduated ? "Thank you for all your help!" : "See you next time!"));
  say(S.progress.graduated ? "Thank you for all your help!" : "Great work! See you next time.");
  await ask([{ id: "done", label: "Finish" }]);
}

async function graduate() {
  S.progress.graduated = true;
  addPoints(20, "graduated");
  await saveProgress();
  chime("badge");
  show(h("div", { class: "certificate" },
    h("div", { class: "icon" }, "🎓"),
    h("h1", { class: "title" }, "Certificate of Wandcraft"),
    h("p", { class: "say" }, `${S.person.name} has completed every lesson of the Magic Wand Academy.`)));
  await say(`Congratulations ${S.person.name}! You've completed the Academy.`);
  await ask([{ id: "ok", label: "Hooray!" }]);
}

// The lessons, until the person stops, the curriculum is done, or the session ends.
async function lessons() {
  S.scratch = { sinceOther: 0, lastSpell: null, skipped: new Set() };
  for (;;) {
    if (!S.suggested && Date.now() - S.started > SESSION_SUGGEST_MIN * 60000) {
      S.suggested = true;
      const p = h("p", { class: "say" });
      show(h("div", { class: "icon" }, "⏰"), p);
      prompt(p, `That's ${SESSION_SUGGEST_MIN} minutes. Great work! Stop here for today, or keep going?`);
      const c = await ask([{ id: "stop", label: "Stop for today" }, { id: "more", label: "Keep going" }]);
      log("menu", { action: c === "stop" ? "stop_at_suggestion" : "continue_past_suggestion" });
      if (c === "stop") return "stopped";
    }
    const id = C.nextTask(S.progress, S.spells.order, S.scratch);
    if (!id) {
      if (C.fraction(S.progress, S.spells.order) < 1) return "stopped"; // Only skipped tasks left today
      return S.progress.graduated ? "done" : "graduated";
    }
    await runTask(id);
  }
}

async function session(resumed) {
  pendingInterrupt = null;
  S.started = Date.now();
  S.suggested = false;
  S.badgesNew = [];
  S.pointsAtStart = S.points;
  updateHeader();
  if (!resumed) {
    if (S.progress.sessions === 0) await tutorial();
    else addPoints(10, "came back");
    S.progress.sessions += 1;
    await saveProgress();
  }
  let reason;
  try {
    reason = await lessons();
  } catch (e) {
    if (!(e instanceof Interrupt)) throw e;
    if (e.reason === "ended") {
      show(h("h1", { class: "title" }, "The session ended"), h("p", { class: "say" }, "Everything so far is saved."));
      await ask([{ id: "ok", label: "OK" }]);
      return;
    }
    reason = "stopped";
  } finally {
    holdLight(false);
  }
  if (reason === "graduated") await graduate();
  await wrapUp(reason);
}

function loadPerson(p) {
  S.person = p;
  S.progress = p.progress && p.progress.v === C.CURRICULUM_VERSION ? p.progress : C.emptyProgress();
  S.progress.counts ||= {};
  S.progress.badges ||= [];
  S.points = p.points || 0;
}

async function main() {
  S.spells = await loadSpells();
  await connect();
  // A reload during a session picks it up again
  if (S.sessionId) {
    const ev = await next(["session", "session_ended"], { timeout: 5000 });
    if (ev.type === "session") {
      const people = (await api("/api/people")).people;
      const p = people.find((x) => x.id === ev.data.person.id);
      if (p) {
        loadPerson(p);
        await session(true);
      }
    }
    S.sessionId = null;
    sessionStorage.removeItem("session");
  }
  for (;;) {
    try {
      loadPerson(await chooseWho());
      updateHeader();
      await wandCheck();
      await startSession();
      updateHeader();
      await session(false);
    } catch (e) {
      if (!(e instanceof Interrupt)) {
        show(h("h1", { class: "title" }, "Something went wrong"), h("p", { class: "say" }, e.message));
        pendingInterrupt = null;
        await ask([{ id: "ok", label: "Start again" }]);
      }
    }
    if (S.sessionId) send({ op: "end", reason: "stopped" }); // Never leave a session open
    S.started = 0;
    S.sessionId = null;
    sessionStorage.removeItem("session");
    updateHeader();
  }
}

// Refit the drawings when the window, the screen's text or the buttons change size.
let fitQueued = false;
const refit = () => {
  if (fitQueued) return;
  fitQueued = true;
  requestAnimationFrame(() => { fitQueued = false; fitDrawings(); });
};
window.addEventListener("resize", refit);
new ResizeObserver(refit).observe($("choices"));
new ResizeObserver(refit).observe($("screen"));

main();
