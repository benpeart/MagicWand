// Magic Wand Academy: the guided, self-service participant app
// (docs/data_collection.md §4-7). The server records the wand's stream and
// captures for the whole session; this app guides the person and logs every
// step, prompt and answer into the same session, so the recordings can be
// labelled afterwards.

import { loadSpells, recentre, pathDistance, similarityHint, drawPath, animatePath } from "./spells.js";
import * as C from "./curriculum.js";
import { unlockAudio, chime, say, setSpeech, speechOn } from "./sound.js";

const APP_VERSION = 1;
const SESSION_SUGGEST_MIN = 15;
const READY_HINT_MS = 12000;
const CAST_WAIT_MS = 10000;
const MAX_ATTEMPTS = 4;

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

function canvas(cls, size) {
  return h("canvas", { class: cls, width: size, height: size });
}

function show(...children) {
  $("screen").replaceChildren(...children);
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

// ---- banner, toast, header ----------------------------------------------------

function banner(text) {
  $("banner").textContent = text || "";
  $("banner").hidden = !text;
}

function wandBanner() {
  if (!S.sessionId || !S.wand) return;
  if (S.wand.connected === false) banner("The wand isn't connected. Pick it up to wake it.");
  else if ((S.wand.status || {}).battery != null && S.wand.status.battery < 15) banner("The wand's battery is low. Ask for help to charge it.");
  else banner(null);
}

let toastTimer = null;
function toast(text) {
  $("toast").textContent = text;
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => ($("toast").hidden = true), 1600);
}

function addPoints(n, why) {
  S.points += n;
  $("points").textContent = `⭐ ${S.points}`;
  toast(`+${n} ⭐`);
  chime("point");
  log("reward", { points: n, why, total: S.points });
}

function updateHeader() {
  $("who").textContent = S.person ? S.person.name : "Magic Wand Academy";
  $("points").hidden = !S.person;
  $("points").textContent = `⭐ ${S.points}`;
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

// Keys on the side of the free hand (docs/data_collection.md §4.3).
const KEYS = {
  right: { good: ["d", " "], wand_error: ["a"], my_error: ["s"] },   // casting right-handed: left hand free
  left: { good: ["ArrowRight", "Enter"], wand_error: ["ArrowLeft"], my_error: ["ArrowDown"] },
};
const KEY_LABEL = { " ": "Space", ArrowRight: "→", ArrowLeft: "←", ArrowDown: "↓", Enter: "Enter" };
let current = []; // the buttons shown: [{id, label, action}]

// The two answers when a cast wasn't right. Which one decides how the cast is used:
// wand_error (it started too early or late, cut the cast off, or drew something the
// person didn't do) is for tuning the detector; my_error (wrong shape or wrong spell)
// is a real but failed attempt, for measuring how forgiving the model is.
const MISTAKES = [
  { id: "wand_error", label: "The wand messed up", action: "wand_error" },
  { id: "my_error", label: "I messed up", action: "my_error" },
];

function keyHint(action) {
  if (!S.person || !action) return null;
  const k = KEYS[S.person.hand][action];
  return k ? k.map((x) => KEY_LABEL[x] || x.toUpperCase()).join(" or ") : null;
}

// Shows buttons and waits for one (button or key). Each option: {id, label, action?, cls?}.
// action is good/wand_error/my_error, which decides the key.
async function ask(options) {
  current = options;
  $("choices").replaceChildren(...options.map((o) => {
    const hint = keyHint(o.action);
    return h("button", { class: o.cls || o.action || "", onclick: () => emit("choice", o.id) },
      o.label, hint ? h("span", { class: "key" }, hint) : null);
  }));
  try {
    const ev = await next(["choice"], { filter: (id) => options.some((o) => o.id === id) });
    return ev.data;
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
  if (!$("overlay").hidden || !current.length) return;
  const keys = S.person ? KEYS[S.person.hand] : { good: [...KEYS.right.good, ...KEYS.left.good] };
  for (const o of current) {
    if (o.action && keys[o.action] && keys[o.action].includes(e.key)) {
      e.preventDefault();
      emit("choice", o.id);
      return;
    }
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
// nudging the person if it takes a while.
async function waitArmed(text, hintEl) {
  let nudged = false;
  while (!armed()) {
    const ev = await next(["wand"], { timeout: READY_HINT_MS, filter: () => armed() });
    if (ev.type === "timeout" && !nudged) {
      nudged = true;
      prompt(hintEl, S.wand && S.wand.connected === false
        ? "The wand is asleep. Pick it up to wake it."
        : "Hold the wand still for a moment, pointing forward.");
    }
  }
  if (hintEl) hintEl.textContent = "";
}

// After "Cast!": the wand's capture, or {miss} when nothing arrives. The wait
// is extended while the wand is still seeing motion.
async function waitForCast(ms = CAST_WAIT_MS) {
  let deadline = Date.now() + ms;
  let sawMotion = false;
  for (;;) {
    const left = deadline - Date.now();
    if (left <= 0) return { miss: true, sawMotion };
    const ev = await next(["capture", "wand"], { timeout: left });
    if (ev.type === "capture") return ev.data;
    if (ev.type === "timeout") return { miss: true, sawMotion };
    if (ev.data.state === "active" || ev.data.state === "completing") {
      sawMotion = true;
      deadline = Math.max(deadline, Date.now() + 5000);
    }
  }
}

// A pause the menu can interrupt.
const pause = (ms) => next([], { timeout: ms });

// ---- tasks ------------------------------------------------------------------------

function spellOf(id) {
  return S.spells.spells[id];
}

// One spell rep (guided, from memory, or free play). Returns "good" when it counts.
async function spellRep(task) {
  const sp = spellOf(task.spell);
  const kind = task.kind; // guided | memory | free
  for (let attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
    const title = h("h1", { class: "title" }, sp.name);
    const ref = canvas("big", 480);
    const say1 = h("p", { class: "say" });
    const hint = h("p", { class: "hint" });
    const label = kind === "guided" ? "Learn" : kind === "memory" ? "From memory" : "Free play";
    show(h("p", { class: "muted" }, label), title, kind === "guided" ? ref : h("div", { class: "icon" }, "🪄"), say1, hint);

    // 1. Ready
    chime("step");
    if (!armed()) {
      prompt(say1, "Pick up the wand and hold it still until the light turns green.");
      await waitArmed(null, hint);
    }
    // 2. Show the spell
    if (kind === "guided") {
      const words = attempt === 1 ? `This is ${sp.name}. ${sp.path}. Watch.` : `Watch ${sp.name} again.`;
      await Promise.all([prompt(say1, words), animatePath(ref, sp.norm, 1600, 2)]);
    } else if (kind === "memory") {
      await prompt(say1, `${sp.name}, from memory.`);
    }
    // 3. Cast
    chime("cast");
    prompt(say1, `Cast ${sp.name}!`);
    hint.textContent = "Hold still at the end: a green flash means it worked, red blinks mean try again.";
    log("step", { phase: "cast", task: task.id, attempt });
    const res = await waitForCast();

    if (res.miss) {
      log("pc_detection", { task: task.id, attempt, saw_motion: res.sawMotion, note: "no capture after the cast prompt" });
      chime("oops");
      show(title, h("p", { class: "say" }, res.sawMotion
        ? "The wand saw you move, but didn't catch a spell. Let's try again."
        : "The wand didn't see a spell that time. Let's try again."));
      say("Let's try again.");
      await ask([{ id: "again", label: "Try again", action: "good" }]);
      continue;
    }
    if (res.status !== "ok" || res.cut_off) {
      // The wand blinked red: too short, too small, or cut off by its time limit
      const why = res.status !== "ok" ? res.status : "cut_off";
      log("judgement", { task: task.id, attempt, value: "wand_rejected", status: why, capture: res.file });
      chime("oops");
      const words = {
        too_short: ["That was a bit quick for the wand. Try a bigger, smoother cast.", "Try a bigger, smoother cast."],
        cut_off: ["That took too long, so the wand cut off the end. Try a quicker cast, and hold still when you finish.",
          "Try a quicker cast."],
      }[why] || ["That was a bit small for the wand. Try a bigger cast.", "Try a bigger cast."];
      show(title, h("p", { class: "say" }, words[0]));
      say(words[1]);
      await ask([{ id: "again", label: "Try again", action: "good" }]);
      continue;
    }

    // 4. Result
    const mine = recentre(res.drawing);
    const dist = pathDistance(mine, sp.norm);
    const refC = canvas("mid", 360), mineC = canvas("mid", 360);
    show(title,
      h("div", { class: "compare" },
        h("figure", {}, refC, h("figcaption", {}, sp.name)),
        h("figure", {}, mineC, h("figcaption", {}, "Your cast"))),
      h("p", { class: "say" }, similarityHint(dist, sp.name)),
      h("p", { class: "hint" }, "Was that the spell you meant to cast?"));
    drawPath(refC, sp.norm);
    drawPath(mineC, mine);
    say("Was that what you meant?");
    // 5. Judge
    const value = await ask([
      { id: "good", label: "Good — that's what I meant", action: "good" },
      ...MISTAKES,
    ]);
    log("judgement", { task: task.id, attempt, value, similarity: Math.round(dist * 1000) / 1000, capture: res.file });
    addPoints(1, "attempt");
    if (value === "good") return "good";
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
    const say1 = h("p", { class: "say" }), hint = h("p", { class: "hint" });
    show(h("p", { class: "muted" }, "Two in a row"), h("h1", { class: "title" }, `${A.name} → ${B.name}`), say1, hint);
    chime("step");
    if (!armed()) { prompt(say1, "Pick up the wand and hold it still until the light turns green."); await waitArmed(null, hint); }
    await prompt(say1, `Cast ${A.name}, then ${B.name}, one right after the other.`);
    chime("cast");
    prompt(say1, `Go! ${A.name}, then ${B.name}.`);
    hint.textContent = "Pause for a moment between the two, and hold still at the end.";
    log("step", { phase: "cast", task: task.id, attempt, spells: [a, b] });
    const caps = [];
    const first = await waitForCast(CAST_WAIT_MS + 4000);
    if (!first.miss) {
      caps.push(first);
      const second = await waitForCast(7000);
      if (!second.miss) caps.push(second);
    }
    const ok = caps.filter((c) => c.status === "ok" && !c.cut_off);
    if (ok.length < 2) {
      log("pc_detection", { task: task.id, attempt, captures: caps.map((c) => c.file), note: "fewer than two spells caught" });
      chime("oops");
      show(h("h1", { class: "title" }, `${A.name} → ${B.name}`),
        h("p", { class: "say" }, `The wand caught ${ok.length === 1 ? "only one spell" : "no spells"}. Let's try again.`));
      await ask([{ id: "again", label: "Try again", action: "good" }]);
      continue;
    }
    const c1 = canvas("mid", 360), c2 = canvas("mid", 360);
    show(h("h1", { class: "title" }, `${A.name} → ${B.name}`),
      h("div", { class: "pair" }, h("figure", {}, c1, h("figcaption", {}, A.name)), h("figure", {}, c2, h("figcaption", {}, B.name))),
      h("p", { class: "hint" }, "Were those the two spells you meant?"));
    drawPath(c1, recentre(ok[0].drawing));
    drawPath(c2, recentre(ok[1].drawing));
    const value = await ask([
      { id: "good", label: "Good", action: "good" },
      ...MISTAKES,
    ]);
    log("judgement", { task: task.id, attempt, value, spells: [a, b], captures: ok.map((c) => c.file) });
    addPoints(1, "attempt");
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
  await ask([{ id: "done", label: "Done", action: "good" }]);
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
    await ask([{ id: "go", label: "Let's go", action: "good" }]);
  } finally {
    onWands = null;
  }
}

// What the wand's light means (led_status.cpp), each dot animated like the real thing.
function ledLegend() {
  const rows = [
    ["off", "Dark", "Asleep, or lying on the table. Pick it up."],
    ["wait", "Yellow", "Wait: hold it still."],
    ["lowbat", "Blinking yellow", "Wait, and the wand needs charging soon."],
    ["ready", "Dim green", "Ready: cast your spell."],
    ["record", "White", "Recording. Hold still when you finish."],
    ["good", "Green flash", "It worked!"],
    ["bad", "Two red blinks", "That one didn't work. Try again."],
  ];
  return h("div", { class: "leds" }, ...rows.map(([cls, look, meaning]) =>
    h("div", { class: "led-row" }, h("span", { class: `led led-${cls}` }), h("b", {}, look), h("span", {}, meaning))));
}

async function tutorial() {
  const keys = S.person.hand === "right"
    ? "on the left of the keyboard: D or Space for Good, A if the wand messed up, S if you messed up"
    : "on the right of the keyboard: → or Enter for Good, ← if the wand messed up, ↓ if you messed up";
  const cards = [
    ["🪄", "Hold the wand like a long pen, pointing forward, away from you."],
    ["✨", "Cast big, smooth spells. The wand sees the path its tip draws in the air."],
    ["💡", "Watch the light on the wand. Yellow means wait: hold it still. Green means ready: cast your spell. " +
      "It turns white while it records. Hold still when you finish: a green flash means it worked, and red blinks mean try again.",
      ledLegend()],
    ["⌨️", `Answer with the big buttons, or with keys ${keys}. Esc opens the menu.`],
    ["🤔", "If a cast isn't right, tell us whose fault it was. The wand messed up: it started too early or too late, cut your cast off, or drew something you didn't do. I messed up: you drew the wrong shape or the wrong spell."],
    ["⭐", "Every try earns a star. There are no wrong answers: telling us honestly what went wrong helps just as much as a good cast."],
  ];
  for (const [icon, text, extra] of cards) {
    const p = h("p", { class: "say" });
    show(h("div", { class: "icon" }, icon), p, extra || null);
    prompt(p, text);
    await ask([{ id: "next", label: "Continue", action: "good" }]);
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
      { id: "buttons", label: "The buttons" }, { id: "nothing", label: "Nothing" }]],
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
  await ask([{ id: "done", label: "Finish", action: "good" }]);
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
  await ask([{ id: "ok", label: "Hooray!", action: "good" }]);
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
      const c = await ask([{ id: "stop", label: "Stop for today", action: "good" }, { id: "more", label: "Keep going", action: "wand_error" }]); // wand_error: just for its key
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
      await ask([{ id: "ok", label: "OK", action: "good" }]);
      return;
    }
    reason = "stopped";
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
        await ask([{ id: "ok", label: "Start again", action: "good" }]);
      }
    }
    if (S.sessionId) send({ op: "end", reason: "stopped" }); // Never leave a session open
    S.started = 0;
    S.sessionId = null;
    sessionStorage.removeItem("session");
    updateHeader();
  }
}

main();
