"use strict";
// Organizer's session console (/console): pick a person, start a session, watch the
// wand live and its casts, mark the recording. The guided participant app
// (docs/data_collection.md §4) builds on this.

const $ = (id) => document.getElementById(id);
const APP = { name: "console", version: 1 };
let ws = null;
let people = [];
let selected = null;
let wands = [];
let sessionId = sessionStorage.getItem("session");
let captures = 0;

async function api(path, opts = {}) {
  const r = await fetch(path, { headers: { "Content-Type": "application/json" }, ...opts });
  if (r.status === 401) { location.href = "/login?next=/console"; throw new Error("signed out"); }
  const body = await r.json();
  if (!r.ok) throw new Error(body.error || r.statusText);
  return body;
}

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

function logEvent(event) {
  send({ op: "event", event, bt: Date.now() });
}

// ---- people ---------------------------------------------------------------

async function loadPeople() {
  people = (await api("/api/people")).people;
  const box = $("people");
  box.replaceChildren(...people.map((p) => {
    const b = document.createElement("button");
    b.textContent = p.name;
    b.className = selected === p.id ? "primary" : "";
    b.onclick = () => { selected = p.id; loadPeople(); updateStart(); };
    return b;
  }));
}

$("new-person").onclick = () => { $("new-form").hidden = false; $("name").focus(); };
$("new-form").onsubmit = async (e) => {
  e.preventDefault();
  $("new-error").textContent = "";
  try {
    const p = await api("/api/people", {
      method: "POST",
      body: JSON.stringify({ name: $("name").value, hand: $("hand").value, age_group: $("age").value || null }),
    });
    selected = p.id;
    $("new-form").hidden = true;
    $("name").value = "";
    await loadPeople();
    updateStart();
  } catch (err) {
    $("new-error").textContent = err.message;
  }
};

// ---- wands ----------------------------------------------------------------

function wandText(w) {
  const s = w.status || {};
  const parts = [w.device_id];
  if (s.battery != null) parts.push(`battery ${s.battery}%`);
  if (s.cal_accuracy != null) parts.push(`calibration ${s.cal_accuracy}/3`);
  if (s.rssi != null) parts.push(`Wi-Fi ${s.rssi} dBm`);
  if (w.low_ram) parts.push(`⚠️ short of memory (lowest ${(s.ram_min / 1024).toFixed(1)} KB free)`);
  if (w.busy) parts.push(`in a session${w.person ? " with " + w.person : ""}`);
  return parts.join(" · ");
}

function showWands() {
  $("wands").textContent = wands.length ? wands.map(wandText).join("\n") : "No wand connected. Pick the wand up to wake it.";
  updateStart();
}

function updateStart() {
  $("start").disabled = !(selected && wands.some((w) => !w.busy));
}

$("start").onclick = () => {
  $("start-error").textContent = "";
  send({ op: "start", person: selected, app: APP });
};

// ---- session ----------------------------------------------------------------

const STATE_CLASS = { armed: "ok", active: "warn", completing: "warn" };

function showWand(w) {
  if (!w.connected) {
    $("state").textContent = "wand disconnected";
    $("state").className = "badge warn";
    return;
  }
  $("state").textContent = w.state || "—";
  $("state").className = "badge " + (STATE_CLASS[w.state] || "");
  $("energy").style.width = Math.min(100, (w.energy / 2.0) * 100) + "%";
  $("wand-status").textContent = wandText(w);
}

function drawCast(points, ok) {
  const c = $("cast");
  const g = c.getContext("2d");
  g.clearRect(0, 0, c.width, c.height);
  if (!points) return;
  const m = Math.max(1, ...points.flatMap(([x, z]) => [Math.abs(x), Math.abs(z)])) * 1.15;
  const px = (x) => c.width / 2 + (x / m) * (c.width / 2);
  const py = (z) => c.height / 2 - (z / m) * (c.height / 2);
  g.lineWidth = 4;
  g.lineCap = "round";
  for (let i = 1; i < points.length; i++) {
    const f = i / (points.length - 1);
    g.strokeStyle = `hsl(${120 - 120 * f}, 70%, 55%)`;
    g.beginPath();
    g.moveTo(px(points[i - 1][0]), py(points[i - 1][1]));
    g.lineTo(px(points[i][0]), py(points[i][1]));
    g.stroke();
  }
  g.fillStyle = ok ? "#5cc98a" : "#e26a6a";
  g.beginPath();
  g.arc(px(points[0][0]), py(points[0][1]), 6, 0, 2 * Math.PI);
  g.fill();
}

function enterSession(id, person) {
  sessionId = id;
  sessionStorage.setItem("session", id);
  $("who").textContent = person ? person.name : "";
  $("session-id").textContent = id;
  $("lobby").hidden = true;
  $("session").hidden = false;
}

function leaveSession() {
  sessionId = null;
  sessionStorage.removeItem("session");
  $("session").hidden = true;
  $("lobby").hidden = false;
  captures = 0;
  drawCast(null);
  $("cast-info").textContent = "Cast a spell.";
  $("cast-count").textContent = "";
}

$("end").onclick = () => send({ op: "end", reason: "stopped" });

const MARKS = ["picked up", "cast", "put down", "false trigger", "missed cast"];
$("marks").replaceChildren(...MARKS.map((m) => {
  const b = document.createElement("button");
  b.textContent = m;
  b.onclick = () => logEvent({ type: "note", text: m });
  return b;
}));

// ---- link -------------------------------------------------------------------

function connect() {
  ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
  ws.onopen = () => {
    $("link").textContent = "connected";
    send({ op: "hello" });
    if (sessionId) send({ op: "resume", session: sessionId });
  };
  ws.onclose = () => {
    $("link").textContent = "reconnecting…";
    setTimeout(connect, 2000);
  };
  ws.onmessage = (e) => {
    const m = JSON.parse(e.data);
    switch (m.type) {
      case "wands": wands = m.wands; showWands(); break;
      case "session": enterSession(m.session, m.person); break;
      case "session_ended": leaveSession(); break;
      case "wand": showWand(m.wand); break;
      case "capture":
        captures++;
        drawCast(m.drawing, m.status === "ok");
        $("cast-info").textContent = `${m.status} · ${m.duration_ms} ms`;
        $("cast-count").textContent = `${captures} this session`;
        break;
      case "error": $("start-error").textContent = m.message; break;
    }
  };
}

loadPeople().then(connect);
