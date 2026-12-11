// Spell references (spells.json): the same 2D normalization as the wand
// (main/gesture_normalize.cpp: 64 points evenly spaced along the path,
// centred, scaled to an RMS radius of 1), drawing, and a similarity hint.

export async function loadSpells() {
  const r = await fetch("/static/spells.json", { cache: "no-store" });
  const s = await r.json();
  for (const [id, sp] of Object.entries(s.spells)) {
    sp.id = id;
    sp.norm = normalize(sp.points);
  }
  return s;
}

// 64 points evenly spaced along the polyline, centred, RMS radius 1.
export function normalize(points, n = 64) {
  const cum = [0];
  for (let i = 1; i < points.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]));
  }
  const total = cum[cum.length - 1] || 1;
  const out = [];
  let seg = 0;
  for (let i = 0; i < n; i++) {
    const s = (total * i) / (n - 1);
    while (seg < points.length - 2 && cum[seg + 1] < s) seg++;
    const span = cum[seg + 1] - cum[seg];
    const t = span > 1e-9 ? Math.min(1, Math.max(0, (s - cum[seg]) / span)) : 0;
    out.push([
      points[seg][0] + t * (points[seg + 1][0] - points[seg][0]),
      points[seg][1] + t * (points[seg + 1][1] - points[seg][1]),
    ]);
  }
  return recentre(out);
}

export function recentre(pts) {
  const mx = pts.reduce((a, p) => a + p[0], 0) / pts.length;
  const mz = pts.reduce((a, p) => a + p[1], 0) / pts.length;
  const c = pts.map(([x, z]) => [x - mx, z - mz]);
  const rms = Math.sqrt(c.reduce((a, [x, z]) => a + x * x + z * z, 0) / c.length) || 1;
  return c.map(([x, z]) => [x / rms, z / rms]);
}

// Mean point distance along the best alignment of the two paths (dynamic
// time warping in a band), so a slightly different start or speed along the
// path doesn't count against the cast. 0 = identical; references for
// different spells are 0.2-0.9 apart.
export function pathDistance(a, b, band = 12) {
  const n = a.length, m = b.length;
  const D = Array.from({ length: n + 1 }, () => new Float64Array(m + 1).fill(Infinity));
  const L = Array.from({ length: n + 1 }, () => new Float64Array(m + 1));
  D[0][0] = 0;
  for (let i = 1; i <= n; i++) {
    for (let j = Math.max(1, i - band); j <= Math.min(m, i + band); j++) {
      const c = Math.hypot(a[i - 1][0] - b[j - 1][0], a[i - 1][1] - b[j - 1][1]);
      let best = D[i - 1][j - 1], len = L[i - 1][j - 1];
      if (D[i - 1][j] < best) { best = D[i - 1][j]; len = L[i - 1][j]; }
      if (D[i][j - 1] < best) { best = D[i][j - 1]; len = L[i][j - 1]; }
      D[i][j] = best + c;
      L[i][j] = len + 1;
    }
  }
  return D[n][m] / L[n][m];
}

// The hint shown after a cast. Advice only: the person's answer is the label.
export function similarityHint(distance, spellName) {
  if (distance == null) return "";
  if (distance < 0.3) return "Very close!";
  if (distance < 0.55) return "A bit different";
  return `Doesn't look much like ${spellName}`;
}

// ---- drawing ------------------------------------------------------------

function frame(canvas, pts) {
  const m = Math.max(1.2, ...pts.flatMap(([x, z]) => [Math.abs(x), Math.abs(z)])) * 1.2;
  const w = canvas.width, h = canvas.height, s = Math.min(w, h) / 2;
  return { px: (x) => w / 2 + (x / m) * s, py: (z) => h / 2 - (z / m) * s };
}

// The path in green-to-red (start to end), a start dot and an arrowhead.
// upTo (0..1) draws only that much of it, for animation.
export function drawPath(canvas, pts, { upTo = 1, faint = false, width = 0 } = {}) {
  const g = canvas.getContext("2d");
  g.clearRect(0, 0, canvas.width, canvas.height);
  if (!pts || pts.length < 2) return;
  const { px, py } = frame(canvas, pts);
  const last = Math.max(1, Math.round(upTo * (pts.length - 1)));
  g.lineCap = "round";
  g.lineJoin = "round";
  g.lineWidth = width || Math.max(4, canvas.width / 45);
  g.globalAlpha = faint ? 0.35 : 1;
  for (let i = 1; i <= last; i++) {
    g.strokeStyle = `hsl(${120 - (120 * i) / (pts.length - 1)}, 75%, 55%)`;
    g.beginPath();
    g.moveTo(px(pts[i - 1][0]), py(pts[i - 1][1]));
    g.lineTo(px(pts[i][0]), py(pts[i][1]));
    g.stroke();
  }
  // Arrowhead at the current end
  const a = pts[Math.max(0, last - 3)], b = pts[last];
  const ang = Math.atan2(-(b[1] - a[1]), b[0] - a[0]);
  const L = g.lineWidth * 3;
  g.fillStyle = `hsl(${120 - (120 * last) / (pts.length - 1)}, 75%, 55%)`;
  g.beginPath();
  g.moveTo(px(b[0]) + Math.cos(ang) * L * 0.6, py(b[1]) + Math.sin(ang) * L * 0.6);
  g.lineTo(px(b[0]) + Math.cos(ang + 2.5) * L, py(b[1]) + Math.sin(ang + 2.5) * L);
  g.lineTo(px(b[0]) + Math.cos(ang - 2.5) * L, py(b[1]) + Math.sin(ang - 2.5) * L);
  g.fill();
  // Start dot
  g.fillStyle = "#5cc98a";
  g.beginPath();
  g.arc(px(pts[0][0]), py(pts[0][1]), g.lineWidth * 1.4, 0, 2 * Math.PI);
  g.fill();
  g.globalAlpha = 1;
}

// Draws the path over ms, `loops` times, with a pause between. Resolves when done.
export function animatePath(canvas, pts, ms = 1500, loops = 2) {
  return new Promise((resolve) => {
    let loop = 0, t0 = null;
    const tick = (t) => {
      if (t0 === null) t0 = t;
      const f = (t - t0) / ms;
      drawPath(canvas, pts, { upTo: Math.min(1, f) });
      if (f < 1.5) return requestAnimationFrame(tick); // Hold the finished path briefly
      if (++loop < loops) { t0 = null; return requestAnimationFrame(tick); }
      resolve();
    };
    requestAnimationFrame(tick);
  });
}
