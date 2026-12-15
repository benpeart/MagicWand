// Chimes (made with Web Audio, no sound files) and spoken prompts (the
// browser's speech). Speech can be turned off; the setting is kept per browser.

let ctx = null;
export let speechOn = localStorage.getItem("speech") !== "off";

// Browsers allow sound only after a click or key press: call this from one.
export function unlockAudio() {
  if (!ctx) {
    try { ctx = new (window.AudioContext || window.webkitAudioContext)(); } catch { ctx = null; }
  }
  if (ctx && ctx.state === "suspended") ctx.resume();
}

function tone(freq, start, dur, type = "sine", gain = 0.18) {
  if (!ctx) return;
  const t = ctx.currentTime + start;
  const o = ctx.createOscillator();
  const g = ctx.createGain();
  o.type = type;
  o.frequency.setValueAtTime(freq, t);
  g.gain.setValueAtTime(0, t);
  g.gain.linearRampToValueAtTime(gain, t + 0.02);
  g.gain.exponentialRampToValueAtTime(0.001, t + dur);
  o.connect(g).connect(ctx.destination);
  o.start(t);
  o.stop(t + dur + 0.05);
}

const CHIMES = {
  step: () => tone(660, 0, 0.25),
  cast: () => { tone(523, 0, 0.18, "triangle"); tone(784, 0.12, 0.35, "triangle"); },
  point: () => { tone(880, 0, 0.12); tone(1175, 0.08, 0.2); },
  // Stars (rewards.js): a bright sparkle when earned, a ding as each lands on the
  // counter (rising, so a bonus climbs), and a short fanfare for a bonus.
  star: () => { [1319, 1568, 2093].forEach((f, i) => tone(f, i * 0.06, 0.25, "triangle", 0.12)); tone(2637, 0.2, 0.35, "sine", 0.06); },
  land: (i = 0) => tone(1047 * Math.pow(2, Math.min(i, 12) / 12), 0, 0.18, "sine", 0.1),
  bonus: () => {
    [523, 659, 784, 1047].forEach((f, i) => tone(f, i * 0.1, 0.3, "triangle", 0.14));
    [1319, 1568].forEach((f) => tone(f, 0.42, 0.6, "triangle", 0.1));
  },
  oops: () => tone(220, 0, 0.3, "sawtooth", 0.08),
  badge: () => [523, 659, 784, 1047].forEach((f, i) => tone(f, i * 0.12, 0.4, "triangle")),
  // Quiet clicks when the wand starts and stops recording. From the PC, not the
  // wand: the wand's motor would shake the IMU in the middle of the spell.
  tick: () => tone(1800, 0, 0.03, "square", 0.05),
  tock: () => tone(1200, 0, 0.03, "square", 0.05),
};

export function chime(name, arg) {
  (CHIMES[name] || CHIMES.step)(arg);
}

export function setSpeech(on) {
  speechOn = on;
  localStorage.setItem("speech", on ? "on" : "off");
  if (!on && window.speechSynthesis) speechSynthesis.cancel();
}

// Speaks text (cancelling anything still being said). Resolves when done,
// or at once when speech is off or unavailable.
export function say(text) {
  if (!speechOn || !window.speechSynthesis || !text) return Promise.resolve();
  speechSynthesis.cancel();
  return new Promise((resolve) => {
    const u = new SpeechSynthesisUtterance(text);
    u.rate = 0.95;
    const done = () => { clearTimeout(timer); resolve(); };
    const timer = setTimeout(done, 1500 + text.length * 90); // Some browsers never fire "end"
    u.onend = done;
    u.onerror = done;
    speechSynthesis.speak(u);
  });
}
