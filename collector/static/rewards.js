// Star rewards you can see and hear: stars fly from the middle of the screen
// to the counter in the top bar, which counts up and glows as each one lands,
// with a word of praise and a chime per star. Feedback from the first new
// participant: they never noticed they were earning stars.
//
// The total is saved by app.js at once (S.points); this only animates the
// number shown, so stopping mid-animation loses nothing.

import { chime } from "./sound.js";

const MAX_FLYING = 10;   // A big bonus sends this many stars; each carries a share
const FLIGHT_MS = 900;
const STAGGER_MS = 110;

const reduced = () => window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

let shown = 0;           // The number on the counter (catches up with the total)
let queue = Promise.resolve();

function setCounter(n) {
  shown = n;
  const el = document.getElementById("points-n");
  if (el) el.textContent = String(n);
}

// Sets the counter without animation (loading a person, a new session).
export function showTotal(n) {
  setCounter(n);
}

function pulseCounter(big) {
  const box = document.getElementById("points");
  if (!box || !box.animate) return;
  box.animate(
    [{ transform: "scale(1)" }, { transform: `scale(${big ? 1.45 : 1.25})`, boxShadow: "0 0 26px 6px #ffd76a" },
      { transform: "scale(1)" }],
    { duration: big ? 520 : 360, easing: "ease-out" });
}

function sparkle(x, y, count = 6) {
  for (let i = 0; i < count; i++) {
    const s = document.createElement("div");
    s.className = "spark";
    s.style.left = `${x}px`;
    s.style.top = `${y}px`;
    document.body.appendChild(s);
    const a = (Math.PI * 2 * i) / count + Math.random() * 0.6;
    const r = 26 + Math.random() * 22;
    s.animate([{ transform: "translate(-50%, -50%) scale(1)", opacity: 1 },
      { transform: `translate(calc(-50% + ${Math.cos(a) * r}px), calc(-50% + ${Math.sin(a) * r}px)) scale(0.2)`, opacity: 0 }],
    { duration: 520, easing: "ease-out" }).onfinish = () => s.remove();
  }
}

// The words that pop up where the stars start. Big text, gone in ~1.6 s.
function burst(text, sub, big) {
  const el = document.createElement("div");
  el.className = "star-burst" + (big ? " big" : "");
  el.append(Object.assign(document.createElement("div"), { className: "star-burst-n", textContent: text }));
  if (sub) el.append(Object.assign(document.createElement("div"), { className: "star-burst-sub", textContent: sub }));
  document.body.appendChild(el);
  const frames = [{ transform: "translate(-50%, -50%) scale(0.4)", opacity: 0 },
    { transform: "translate(-50%, -50%) scale(1.08)", opacity: 1, offset: 0.18 },
    { transform: "translate(-50%, -50%) scale(1)", opacity: 1, offset: 0.7 },
    { transform: "translate(-50%, -80%) scale(0.95)", opacity: 0 }];
  el.animate(frames, { duration: big ? 2400 : 1600, easing: "ease-out" }).onfinish = () => el.remove();
}

function flyOne(from, to, delay) {
  return new Promise((resolve) => {
    const s = document.createElement("div");
    s.className = "flying-star";
    s.textContent = "⭐";
    document.body.appendChild(s);
    // A curve: up and out to one side, then into the counter
    const midX = (from.x + to.x) / 2 + (Math.random() - 0.5) * 240;
    const midY = Math.min(from.y, to.y) - 60 - Math.random() * 80;
    const anim = s.animate([
      { left: `${from.x}px`, top: `${from.y}px`, transform: "translate(-50%, -50%) scale(0.3) rotate(0deg)", opacity: 0 },
      { left: `${from.x}px`, top: `${from.y}px`, transform: "translate(-50%, -50%) scale(1.6) rotate(40deg)", opacity: 1, offset: 0.15 },
      { left: `${midX}px`, top: `${midY}px`, transform: "translate(-50%, -50%) scale(1.2) rotate(200deg)", opacity: 1, offset: 0.55 },
      { left: `${to.x}px`, top: `${to.y}px`, transform: "translate(-50%, -50%) scale(0.6) rotate(360deg)", opacity: 0.9 },
    ], { duration: FLIGHT_MS, delay, easing: "cubic-bezier(.45,.05,.55,.95)", fill: "backwards" });
    anim.onfinish = () => { s.remove(); resolve(); };
  });
}

const centre = (el) => {
  const r = el.getBoundingClientRect();
  return { x: r.left + r.width / 2, y: r.top + r.height / 2 };
};

// Shows n stars earned. Resolves when the counter has caught up (callers needn't wait).
export function celebrate(n, total, { text = null, sub = null } = {}) {
  const run = async () => {
    const box = document.getElementById("points");
    const big = n >= 5;
    const label = text || `+${n} ${n === 1 ? "star" : "stars"}`;
    chime(big ? "bonus" : "star");
    if (reduced() || !box || box.hidden || !document.body.animate) {
      burst(label, sub, big);
      setCounter(total);
      pulseCounter(big);
      return;
    }
    const screen = document.getElementById("screen");
    const from = screen ? centre(screen) : { x: innerWidth / 2, y: innerHeight / 2 };
    burst(label, sub, big);
    const to = centre(box);
    const flying = Math.min(n, MAX_FLYING);
    const start = total - n;
    const lands = [];
    for (let i = 0; i < flying; i++) {
      const delay = 250 + i * STAGGER_MS;
      lands.push(flyOne(from, to, delay).then(() => {
        // Each star carries an even share; the last one lands on the total
        setCounter(i === flying - 1 ? total : Math.max(shown, start + Math.round((n * (i + 1)) / flying)));
        pulseCounter(big && i === flying - 1);
        sparkle(to.x, to.y, big ? 8 : 6);
        chime("land", i);
      }));
    }
    await Promise.all(lands);
    setCounter(total); // In case anything else changed the total meanwhile
  };
  queue = queue.then(run, run);
  return queue;
}
