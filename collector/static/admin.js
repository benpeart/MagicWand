"use strict";
const $ = (id) => document.getElementById(id);

function cell(text) {
  const td = document.createElement("td");
  td.textContent = text == null ? "" : String(text);
  return td;
}

function wandLine(w) {
  const s = w.status || {};
  return [
    w.device_id,
    w.firmware,
    s.battery != null ? `battery ${s.battery}%` : null,
    s.cal_accuracy != null ? `calibration ${s.cal_accuracy}/3` : null,
    s.rssi != null ? `Wi-Fi ${s.rssi} dBm` : null,
    w.low_ram ? `⚠️ short of memory (lowest ${(s.ram_min / 1024).toFixed(1)} KB free)` : null,
    w.busy ? `in a session with ${w.person}` : "free",
  ].filter(Boolean).join(" · ");
}

async function refresh() {
  const r = await fetch("/api/admin/overview");
  if (r.status === 401) { location.href = "/login?next=/admin"; return; }
  const d = await r.json();
  $("wands").textContent = d.wands.length ? d.wands.map(wandLine).join("\n") : "No wand connected.";
  $("live").textContent = d.live.length
    ? d.live.map((s) => `${s.person} on ${s.device_id}: ${s.health.records} readings, ${s.health.captures} captures, ` +
        `${s.health.lost_readings} lost, ${s.health.to_review || 0} to review, ${s.browsers} browser(s)`).join("\n")
    : "None.";

  const rows = d.people.map((p) => {
    const tr = document.createElement("tr");
    const lost = p.sessions.reduce((n, s) => n + ((s.health && s.health.lost_readings) || 0), 0);
    const caps = p.sessions.reduce((n, s) => n + s.captures, 0);
    const review = p.sessions.reduce((n, s) => n + ((s.health && s.health.to_review) || 0), 0);
    tr.append(cell(p.name), cell(p.hand), cell(p.age_group || "—"), cell(p.points), cell(p.sessions.length),
      cell(caps), cell(lost), cell(review));
    const td = document.createElement("td");
    const del = document.createElement("button");
    del.className = "danger";
    del.textContent = "Delete";
    del.onclick = async () => {
      if (!confirm(`Delete ${p.name} and all their recordings? This can't be undone.`)) return;
      const res = await fetch(`/api/admin/people/${encodeURIComponent(p.id)}`, { method: "DELETE" });
      $("error").textContent = res.ok ? "" : (await res.json()).error;
      refresh();
    };
    td.append(del);
    tr.append(td);
    return tr;
  });
  $("people").replaceChildren(...rows);
}

refresh();
setInterval(refresh, 5000);
