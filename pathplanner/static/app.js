'use strict';
/* Mähplaner – Oberfläche. Rechnet nichts selbst: Planung/Simulation macht server.py. */

const $ = id => document.getElementById(id);
const cv = $('cv'), ctx = cv.getContext('2d');
const AREA_COLORS = ['#3f9a5c', '#2f7fb5', '#b5822f', '#8a5cb5', '#b54a5c', '#3aa3a0'];
const KIND_STYLE = {
  lane:      { c: '#2f8f4e', dash: [] },
  headland:  { c: '#0b7f86', dash: [] },
  turn:      { c: '#2b8fb3', dash: [] },
  fill:      { c: '#7a3fb0', dash: [] },
  transfer:  { c: '#d98a1c', dash: [6, 4] },
  transit:   { c: '#8a5a2b', dash: [8, 4] },
  transit_unverified: { c: '#d0352b', dash: [4, 4] },
  undock:    { c: '#c2185b', dash: [3, 3] },          // rückwärts aus der Station
  dock:      { c: '#c2185b', dash: [] },               // vorwärts in die Station
};
const MODE_HINT = {
  view: 'Ziehen = verschieben, Mausrad = zoomen, Klick = auswählen',
  edit: 'Station ziehen = verschieben, Pfeilspitze ziehen = Ausfahrrichtung · Eckpunkt ziehen = verschieben · ◇ ziehen = Punkt einfügen · Rechtsklick auf Eckpunkt = löschen · Klick = auswählen · Entf = Element löschen · freie Stelle ziehen = Ansicht verschieben',
  area: 'Klicks setzen Randpunkte · Doppelklick, Enter, Rechtsklick oder Klick auf Startpunkt = fertig · Rücktaste = letzten Punkt weg · Esc = abbrechen',
  hole: 'Sperrzone (Beet, Baum…) innerhalb einer Fläche zeichnen · Abschluss wie bei Fläche',
  transit: 'Verbindungsweg (z. B. ums Haus herum) zwischen Station und Flächen bzw. zwischen Flächen · Enden rasten am Flächenrand/an der Station ein · grünes Ende = angebunden, rot = nicht angebunden',
  return: 'Klick auf einen beliebigen Punkt = Rückweg zur Station bei leerem Akku (nur in Flächen und auf Wegen) · so rechnet ihn auch der Roboter',
  split: 'Schnittlinie quer durch die Fläche klicken – Anfang und Ende AUSSERHALB der Fläche · Doppelklick, Enter oder Rechtsklick = teilen · Esc = abbrechen',
  obstacle: 'Klick = Hindernis setzen (nur Simulation, dem Roboter vorher unbekannt) · Rechtsklick = entfernen',
  mapedit: 'Karte bearbeiten: linke Maustaste = malen · Linie: ziehen, Umschalt = waagrecht/senkrecht/45° · P/L = Pinsel/Linie · 1/2/3 = Wand/Frei/Unbekannt · rechte Maustaste = verschieben · Strg+Z = rückgängig',
};

const S = {
  project: emptyProject(), name: '', dirty: false,
  plan: null, planStale: false, sim: null,
  view: { scale: 40, ox: 300, oy: 300 },
  mode: 'view', sel: null, draw: null, drag: null, mouse: null,
  hist: [], fut: [],
  layers: { swath: true, moves: true, missed: true, lanes: true },
  defaults: {}, playing: false,
};

function emptyProject() {
  return { version: 1, dock: { x: 0, y: 0, yaw: 0 }, areas: [], transits: [], settings: {}, sim_obstacles: [] };
}
const uid = p => p + Date.now().toString(36) + Math.floor(Math.random() * 1e4).toString(36);
const store = {
  get(k, d) { try { const v = localStorage.getItem('maehplaner.' + k); return v == null ? d : v; } catch { return d; } },
  set(k, v) { try { localStorage.setItem('maehplaner.' + k, v); } catch { /* egal */ } },
};

// ── Server ──────────────────────────────────────────────────────────────────
async function api(method, path, body) {
  const r = await fetch(path, {
    method, headers: body !== undefined ? { 'Content-Type': 'application/json' } : {},
    body: body !== undefined ? JSON.stringify(body) : undefined,
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.error || r.statusText);
  return data;
}

function toast(msg, err = false, ms = 3500) {
  const t = $('toast');
  t.textContent = msg; t.className = err ? 'err' : ''; t.hidden = false;
  clearTimeout(toast.t); toast.t = setTimeout(() => { t.hidden = true; }, ms);
}
async function busy(btn, fn) {
  btn.disabled = true;
  try { await fn(); } catch (e) { toast(e.message, true, 6000); } finally { btn.disabled = false; }
}

// ── Verlauf / Änderungen ────────────────────────────────────────────────────
function snapshot() {
  S.hist.push(JSON.stringify(S.project));
  if (S.hist.length > 200) S.hist.shift();
  S.fut = [];
  changed();
}
function changed() {
  S.dirty = true; $('dirty').hidden = false;
  saveDraft();
  if (S.plan) S.planStale = true;
  S.sim = null;
  refreshSide(); redraw();
}
function undo() {
  if (!S.hist.length) return;
  S.fut.push(JSON.stringify(S.project));
  S.project = JSON.parse(S.hist.pop());
  fixSel(); changed();
}
function redo() {
  if (!S.fut.length) return;
  S.hist.push(JSON.stringify(S.project));
  S.project = JSON.parse(S.fut.pop());
  fixSel(); changed();
}
function fixSel() { if (S.sel && !selObj()) S.sel = null; }
function setClean() { S.dirty = false; $('dirty').hidden = true; store.set('draft', ''); }
/** Ungespeicherte Änderungen im Browser ablegen – überstehen Neuladen und Absturz. */
let draftTimer = 0;
function saveDraft() {
  clearTimeout(draftTimer);
  draftTimer = setTimeout(() => store.set('draft', JSON.stringify({ name: S.name, project: S.project, t: Date.now() })), 300);
}
window.addEventListener('pagehide', () => { if (S.dirty) store.set('draft', JSON.stringify({ name: S.name, project: S.project, t: Date.now() })); });

// ── Koordinaten ─────────────────────────────────────────────────────────────
const W2S = (x, y) => [x * S.view.scale + S.view.ox, -y * S.view.scale + S.view.oy];
const S2W = (sx, sy) => [(sx - S.view.ox) / S.view.scale, -(sy - S.view.oy) / S.view.scale];

function fitView() {
  const pts = [[0, 0]];
  for (const a of S.project.areas) pts.push(...a.boundary);
  for (const t of S.project.transits) pts.push(...t.points);
  if (pts.length < 2) { pts.push([-5, -5], [5, 5]); }
  const mb = typeof mapBounds === 'function' ? mapBounds() : null;   // gestrichelte Kartengröße mit anzeigen
  if (mb) pts.push([mb[0], mb[1]], [mb[2], mb[3]]);
  const xs = pts.map(p => p[0]), ys = pts.map(p => p[1]);
  const [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  const w = cv.clientWidth, h = cv.clientHeight, m = 40;
  S.view.scale = Math.max(2, Math.min((w - 2 * m) / Math.max(x1 - x0, 1), (h - 2 * m) / Math.max(y1 - y0, 1)));
  S.view.ox = w / 2 - (x0 + x1) / 2 * S.view.scale;
  S.view.oy = h / 2 + (y0 + y1) / 2 * S.view.scale;
  redraw();
}

// ── Geometrie-Helfer ────────────────────────────────────────────────────────
function pointInPoly(p, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > p[1]) !== (yj > p[1]) && p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}
function distSeg(p, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
  const t = L2 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2)) : 0;
  return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
}
function polyArea(p) {
  let s = 0;
  for (let i = 0, j = p.length - 1; i < p.length; j = i++) s += (p[j][0] + p[i][0]) * (p[j][1] - p[i][1]);
  return Math.abs(s / 2);
}
function polyLen(p, closed) {
  let s = 0;
  for (let i = 1; i < p.length; i++) s += Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]);
  if (closed && p.length > 2) s += Math.hypot(p[0][0] - p.at(-1)[0], p[0][1] - p.at(-1)[1]);
  return s;
}
function simplifyDP(pts, tol) {          // Douglas-Peucker
  if (pts.length < 3) return pts.slice();
  const keep = new Uint8Array(pts.length); keep[0] = keep[pts.length - 1] = 1;
  const stack = [[0, pts.length - 1]];
  while (stack.length) {
    const [a, b] = stack.pop();
    let best = -1, bi = -1;
    for (let i = a + 1; i < b; i++) {
      const d = distSeg(pts[i], pts[a], pts[b]);
      if (d > best) { best = d; bi = i; }
    }
    if (best > tol) { keep[bi] = 1; stack.push([a, bi], [bi, b]); }
  }
  return pts.filter((_, i) => keep[i]);
}
const r3 = v => Math.round(v * 1000) / 1000;

function nearestOnRing(p, ring) {
  let best = null;
  for (let i = 0; i < ring.length; i++) {
    const a = ring[i], b = ring[(i + 1) % ring.length];
    const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
    const t = L2 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2)) : 0;
    const q = [a[0] + t * dx, a[1] + t * dy], d = Math.hypot(p[0] - q[0], p[1] - q[1]);
    if (!best || d < best.d) best = { q, d };
  }
  return best;
}
/** Wege-Enden rasten an Station (Ursprung) bzw. Flächenrand ein (12 px Fangradius). */
function snapPt(w, sx, sy) {
  const [dx, dy] = W2S(0, 0);
  if (Math.hypot(sx - dx, sy - dy) < 12) return [0, 0];
  let best = null;
  for (const a of S.project.areas) {
    const n = nearestOnRing(w, a.boundary);
    if (!best || n.d < best.d) best = n;
  }
  return best && best.d * S.view.scale < 12 ? best.q : w;
}
/** Wie der Planer: Ende gehört zur Station/Fläche, wenn höchstens attach_tol entfernt. */
function attachedTo(p) {
  const tol = S.project.settings?.attach_tol ?? S.defaults.attach_tol ?? 1.0;
  if (Math.hypot(p[0], p[1]) <= tol) return 'dock';
  for (const a of S.project.areas)
    if (pointInPoly(p, a.boundary) || nearestOnRing(p, a.boundary).d <= tol) return a.id;
  return null;
}

const DOCK_ARROW = 24;                         // Pfeillänge der Station in Pixeln
const dockYaw = () => S.project.dock?.yaw || 0;

/** Alle Koordinaten verschieben (Station bleibt Ursprung). */
function translateProject(dx, dy) {
  const mv = p => { p[0] = r3(p[0] + dx); p[1] = r3(p[1] + dy); };
  for (const a of S.project.areas) { a.boundary.forEach(mv); (a.holes || []).forEach(h => h.forEach(mv)); }
  for (const t of S.project.transits) t.points.forEach(mv);
  for (const o of S.project.sim_obstacles || []) { o.x = r3(o.x + dx); o.y = r3(o.y + dy); }
  const m = S.project.dock_in_map;                // Lage der Station in der Slamware-Karte nachführen
  if (m) { m.x = r3(m.x - dx); m.y = r3(m.y - dy); }
}
function refreshDockField() {
  const f = $('dockYaw');
  if (document.activeElement !== f) f.value = Math.round(dockYaw() * 180 / Math.PI * 10) / 10;
}

// ── Auswahl ─────────────────────────────────────────────────────────────────
function selObj() {
  const s = S.sel; if (!s) return null;
  if (s.kind === 'area') {
    const a = S.project.areas.find(a => a.id === s.id);
    if (!a) return null;
    if (s.hole >= 0) { const h = a.holes?.[s.hole]; return h ? { obj: a, pts: h, closed: true } : null; }
    return { obj: a, pts: a.boundary, closed: true };
  }
  const t = S.project.transits.find(t => t.id === s.id);
  return t ? { obj: t, pts: t.points, closed: false } : null;
}
const HIT_V = 10, HIT_M = 9, HIT_LINE = 10;      // Fangradien in Bildschirmpixeln

function pick(w) {
  const tol = HIT_LINE / S.view.scale;
  for (const t of S.project.transits) {
    for (let i = 1; i < t.points.length; i++)
      if (distSeg(w, t.points[i - 1], t.points[i]) < tol) return { kind: 'transit', id: t.id };
  }
  for (const a of [...S.project.areas].reverse()) {
    for (let i = 0; i < (a.holes || []).length; i++)
      if (pointInPoly(w, a.holes[i])) return { kind: 'area', id: a.id, hole: i };
    if (pointInPoly(w, a.boundary)) return { kind: 'area', id: a.id, hole: -1 };
  }
  return null;
}
function handleAt(sx, sy) {
  const so = selObj(); if (!so) return null;
  const P = so.pts;
  for (let i = 0; i < P.length; i++) {
    const [x, y] = W2S(...P[i]);
    if (Math.hypot(sx - x, sy - y) < HIT_V) return { type: 'v', i };
  }
  const n = so.closed ? P.length : P.length - 1;
  for (let i = 0; i < n; i++) {
    const a = P[i], b = P[(i + 1) % P.length];
    const [x, y] = W2S((a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
    if (Math.hypot(sx - x, sy - y) < HIT_M) return { type: 'm', i };
  }
  return null;
}
/** Alle editierbaren Punktlisten; Wege zuerst (ihre Enden liegen oft auf Flächenrändern). */
function allElements() {
  const out = [];
  for (const t of S.project.transits) out.push({ sel: { kind: 'transit', id: t.id }, pts: t.points });
  for (const a of S.project.areas) {
    (a.holes || []).forEach((h, j) => out.push({ sel: { kind: 'area', id: a.id, hole: j }, pts: h }));
    out.push({ sel: { kind: 'area', id: a.id, hole: -1 }, pts: a.boundary });
  }
  return out;
}
/** Was liegt unter der Maus? {sel, type: 'v' (Eckpunkt) | 'm' (Einfügepunkt) | 'e' (Element), i} */
function hoverTarget(sx, sy) {
  const dt = dockTarget(sx, sy);
  if (dt) return dt;
  const hd = handleAt(sx, sy);
  if (hd) return { sel: S.sel, ...hd };
  let best = null;
  for (const el of allElements()) {
    el.pts.forEach((p, i) => {
      const [x, y] = W2S(...p), d = Math.hypot(sx - x, sy - y);
      if (d < HIT_V && (!best || d < best.d - 0.5)) best = { sel: el.sel, type: 'v', i, d };
    });
  }
  if (best) return best;
  const hit = pick(S2W(sx, sy));
  return hit ? { sel: hit, type: 'e' } : null;
}
const sameSel = (a, b) => !!(a && b && a.kind === b.kind && a.id === b.id && (a.kind === 'transit' || a.hole === b.hole));

// ── Zeichnen ────────────────────────────────────────────────────────────────
let raf = 0;
function redraw() { if (!raf) raf = requestAnimationFrame(() => { raf = 0; draw(); }); }
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

function resize() {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.round(cv.clientWidth * dpr), h = Math.round(cv.clientHeight * dpr);
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  redraw();
}

function pathPoly(pts, close = true) {
  pts.forEach((p, i) => { const [x, y] = W2S(...p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  if (close) ctx.closePath();
}
function segPath(s) {
  if (s.t === 'L') {
    const [a, b] = W2S(s.x0, s.y0), [c, d] = W2S(s.x1, s.y1);
    ctx.moveTo(a, b); ctx.lineTo(c, d);
  } else if (s.t === 'A') {
    const [cx, cy] = W2S(s.cx, s.cy), r = s.r * S.view.scale, a0 = -s.a0, a1 = -(s.a0 + s.da);
    ctx.moveTo(cx + r * Math.cos(a0), cy + r * Math.sin(a0));
    ctx.arc(cx, cy, r, a0, a1, s.da > 0);
  }
}
function segEnd(s) {
  if (s.t === 'L') return [s.x1, s.y1, Math.atan2(s.y1 - s.y0, s.x1 - s.x0)];
  if (s.t === 'A') {
    const a = s.a0 + s.da, g = s.da > 0 ? 1 : -1;
    return [s.cx + s.r * Math.cos(a), s.cy + s.r * Math.sin(a), a + g * Math.PI / 2];
  }
  return [s.x, s.y, s.h1];
}

function drawGrid(w, h) {
  const steps = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100];
  const step = steps.find(s => s * S.view.scale >= 28) || 100;
  const [x0, y1] = S2W(0, 0), [x1, y0] = S2W(w, h);
  ctx.lineWidth = 1;
  for (const major of [false, true]) {
    ctx.strokeStyle = css(major ? '--grid2' : '--grid');
    ctx.beginPath();
    const st = major ? step * 5 : step;
    for (let x = Math.ceil(x0 / st) * st; x <= x1; x += st) { const [sx] = W2S(x, 0); ctx.moveTo(Math.round(sx) + .5, 0); ctx.lineTo(Math.round(sx) + .5, h); }
    for (let y = Math.ceil(y0 / st) * st; y <= y1; y += st) { const [, sy] = W2S(0, y); ctx.moveTo(0, Math.round(sy) + .5); ctx.lineTo(w, Math.round(sy) + .5); }
    ctx.stroke();
  }
  ctx.fillStyle = css('--muted'); ctx.font = '11px system-ui';
  ctx.fillText(`Raster ${step} m`, 8, h - 8);
}

function draw() {
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(cv.clientWidth * dpr) || cv.height !== Math.round(cv.clientHeight * dpr)) {
    cv.width = Math.round(cv.clientWidth * dpr); cv.height = Math.round(cv.clientHeight * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);   // Bild = Anzeige, sonst liegen Klicks neben den Punkten
  }
  const w = cv.clientWidth, h = cv.clientHeight;
  ctx.fillStyle = css('--canvas'); ctx.fillRect(0, 0, w, h);
  drawGrid(w, h);
  const P = S.project;

  // Flächen mit Sperrzonen
  P.areas.forEach((a, i) => {
    const col = AREA_COLORS[i % AREA_COLORS.length];
    ctx.beginPath(); pathPoly(a.boundary); (a.holes || []).forEach(hh => pathPoly(hh));
    ctx.globalAlpha = .16; ctx.fillStyle = col; ctx.fill('evenodd'); ctx.globalAlpha = 1;
    ctx.lineWidth = 1.5; ctx.strokeStyle = col; ctx.setLineDash([]);
    ctx.beginPath(); pathPoly(a.boundary); ctx.stroke();
    ctx.setLineDash([4, 3]); ctx.strokeStyle = '#b3261e';
    (a.holes || []).forEach(hh => { ctx.beginPath(); pathPoly(hh); ctx.stroke(); });
    ctx.setLineDash([]);
    const c = a.boundary.reduce((s, p) => [s[0] + p[0] / a.boundary.length, s[1] + p[1] / a.boundary.length], [0, 0]);
    const [sx, sy] = W2S(...c);
    ctx.fillStyle = col; ctx.font = '600 12px system-ui'; ctx.textAlign = 'center';
    ctx.fillText(`${i + 1}. ${a.name || a.id}`, sx, sy); ctx.textAlign = 'left';
  });

  drawSlamMap();
  drawPlan();

  // Verbindungswege
  for (const t of P.transits) {
    ctx.beginPath(); pathPoly(t.points, false);
    ctx.lineWidth = 3; ctx.strokeStyle = '#8a5a2b'; ctx.setLineDash([8, 5]); ctx.stroke(); ctx.setLineDash([]);
    for (const e of [t.points[0], t.points.at(-1)]) {   // grün = angebunden, rot = hängt in der Luft
      const [x, y] = W2S(...e);
      ctx.beginPath(); ctx.arc(x, y, 5, 0, 7);
      ctx.fillStyle = attachedTo(e) ? '#2f9a4f' : '#d0352b'; ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
    }
  }

  drawSim();
  drawObstacles();
  drawMeStroke();

  if (S.ret && S.mode === 'return') {                   // getesteter Rückweg
    ctx.beginPath(); pathPoly(S.ret.path, false);
    ctx.lineWidth = 4; ctx.strokeStyle = '#c2185b'; ctx.setLineDash([10, 5]); ctx.stroke(); ctx.setLineDash([]);
    const [sx, sy] = W2S(...S.ret.path[0]);
    ctx.beginPath(); ctx.arc(sx, sy, 6, 0, 7); ctx.fillStyle = '#c2185b'; ctx.fill();
    ctx.font = '600 12px system-ui'; ctx.fillText(`${S.ret.length} m zur Station`, sx + 10, sy - 8);
  }

  // Hindernisse (Simulation)
  for (const o of P.sim_obstacles || []) {
    const [x, y] = W2S(o.x, o.y);
    ctx.beginPath(); ctx.arc(x, y, o.r * S.view.scale, 0, 2 * Math.PI);
    ctx.fillStyle = 'rgba(200,40,30,.35)'; ctx.fill(); ctx.strokeStyle = '#b3261e'; ctx.lineWidth = 1.5; ctx.stroke();
  }

  drawRobot();

  // Ladestation = Ursprung, Pfeil = Ausfahrrichtung
  {
    const [x, y] = W2S(0, 0), yaw = dockYaw();
    ctx.save(); ctx.translate(x, y); ctx.rotate(-yaw);
    ctx.fillStyle = '#c77d00'; ctx.fillRect(-7, -7, 14, 14);
    ctx.strokeStyle = '#c77d00'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(7, 0); ctx.lineTo(DOCK_ARROW, 0); ctx.lineTo(DOCK_ARROW - 6, -5);
    ctx.moveTo(DOCK_ARROW, 0); ctx.lineTo(DOCK_ARROW - 6, 5); ctx.stroke();
    if (S.mode === 'edit' || S.mode === 'view') {  // Drehgriff an der Pfeilspitze
      ctx.beginPath(); ctx.arc(DOCK_ARROW, 0, 5, 0, 7);
      ctx.fillStyle = css('--panel'); ctx.fill(); ctx.stroke();
    }
    ctx.restore();
    ctx.fillStyle = css('--text'); ctx.font = '11px system-ui'; ctx.fillText('Station', x - 18, y + 22);
    const hv = S.hover;
    if (hv && (hv.type === 'dock' || hv.type === 'dockrot')) {
      const [hx, hy] = hv.type === 'dock' ? [x, y] : [x + DOCK_ARROW * Math.cos(yaw), y - DOCK_ARROW * Math.sin(yaw)];
      ctx.beginPath(); ctx.arc(hx, hy, 11, 0, 7);
      ctx.lineWidth = 2.5; ctx.strokeStyle = css('--accent'); ctx.stroke();
    }
  }

  // Auswahl mit Griffen
  const so = selObj();
  if (so) {
    ctx.beginPath(); pathPoly(so.pts, so.closed);
    ctx.lineWidth = 3; ctx.strokeStyle = css('--accent'); ctx.stroke();
    if (S.mode === 'edit') {
      const n = so.closed ? so.pts.length : so.pts.length - 1;
      ctx.fillStyle = css('--panel'); ctx.strokeStyle = css('--accent'); ctx.lineWidth = 1;
      for (let i = 0; i < n; i++) {
        const a = so.pts[i], b = so.pts[(i + 1) % so.pts.length];
        const [x, y] = W2S((a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
        ctx.beginPath(); ctx.moveTo(x, y - 4); ctx.lineTo(x + 4, y); ctx.lineTo(x, y + 4); ctx.lineTo(x - 4, y); ctx.closePath();
        ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = css('--accent');
      for (const p of so.pts) { const [x, y] = W2S(...p); ctx.fillRect(x - 3.5, y - 3.5, 7, 7); }
    }
  }

  if (S.mode === 'edit') {
    // Eckpunkte nicht ausgewählter Elemente (direkt ziehbar) – sehr dichte Ränder ausgenommen
    ctx.fillStyle = css('--text'); ctx.globalAlpha = .55;
    for (const el of allElements()) {
      if (sameSel(el.sel, S.sel) || (el.sel.kind === 'area' && el.sel.hole < 0 && el.pts.length > 150)) continue;
      for (const p of el.pts) { const [x, y] = W2S(...p); ctx.fillRect(x - 2.5, y - 2.5, 5, 5); }
    }
    ctx.globalAlpha = 1;
    const hv = S.hover;
    if (hv && hv.type !== 'e') {
      const el = allElements().find(el => sameSel(el.sel, hv.sel));
      let p = el && el.pts[hv.i];
      if (p && hv.type === 'm') { const b = el.pts[(hv.i + 1) % el.pts.length]; p = [(p[0] + b[0]) / 2, (p[1] + b[1]) / 2]; }
      if (p) {
        const [x, y] = W2S(...p);
        ctx.beginPath(); ctx.arc(x, y, 9, 0, 7);
        ctx.fillStyle = 'rgba(255,255,255,.35)'; ctx.fill();
        ctx.lineWidth = 2.5; ctx.strokeStyle = css('--accent'); ctx.stroke();
      }
    } else if (hv && hv.type === 'e' && !sameSel(hv.sel, S.sel)) {
      const el = allElements().find(el => sameSel(el.sel, hv.sel));
      if (el) {
        ctx.beginPath(); pathPoly(el.pts, el.sel.kind !== 'transit');
        ctx.lineWidth = 2; ctx.strokeStyle = css('--accent'); ctx.globalAlpha = .6; ctx.stroke(); ctx.globalAlpha = 1;
      }
    }
  }

  // Zeichnung in Arbeit
  if (S.draw) {
    const pts = S.draw.pts.slice();
    if (S.mouse) pts.push(S2W(S.mouse[0], S.mouse[1]));
    ctx.beginPath(); pathPoly(pts, false);
    ctx.lineWidth = 2; ctx.strokeStyle = S.draw.kind === 'hole' || S.draw.kind === 'split' ? '#b3261e' : S.draw.kind === 'transit' ? '#8a5a2b' : css('--accent');
    ctx.setLineDash([5, 4]); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = ctx.strokeStyle;
    S.draw.pts.forEach((p, i) => { const [x, y] = W2S(...p); ctx.beginPath(); ctx.arc(x, y, i ? 3 : 5, 0, 7); ctx.fill(); });
  }
}

function drawPlan() {
  const plan = S.plan; if (!plan) return;
  const segs = plan.segments, n = +$('progress').value, sc = S.view.scale;
  ctx.globalAlpha = S.planStale ? .35 : 1;
  ctx.lineCap = 'round'; ctx.lineJoin = 'round';
  if (S.layers.swath) {
    ctx.beginPath();
    for (let i = 0; i < n; i++) if (segs[i].mow) segPath(segs[i]);
    ctx.lineWidth = Math.max(1, plan.settings.cut_width * sc);
    ctx.strokeStyle = 'rgba(70,160,90,.28)'; ctx.stroke();
  }
  if ((plan.violations || []).length) {          // verbotene Fahrten (außerhalb Flächen/Wege)
    ctx.beginPath(); for (const v of plan.violations) pathPoly(v, false);
    ctx.lineWidth = 5; ctx.strokeStyle = '#d0352b'; ctx.setLineDash([6, 4]); ctx.stroke(); ctx.setLineDash([]);
  }
  if (S.layers.missed && !S.planStale) {
    ctx.beginPath(); for (const m of plan.stats.missed || []) pathPoly(m);
    ctx.fillStyle = 'rgba(210,40,30,.55)'; ctx.fill();
  }
  for (const [kind, st] of Object.entries(KIND_STYLE)) {
    const isMove = !['lane', 'headland', 'turn', 'fill'].includes(kind);
    if (isMove ? !S.layers.moves : !S.layers.lanes) continue;
    ctx.beginPath();
    for (let i = 0; i < n; i++) if (segs[i].k === kind) segPath(segs[i]);
    ctx.lineWidth = isMove ? 2 : 1.2; ctx.strokeStyle = st.c; ctx.setLineDash(st.dash); ctx.stroke();
  }
  ctx.setLineDash([]);
  if (S.layers.moves) {                     // Drehen auf der Stelle
    ctx.fillStyle = '#d98a1c';
    for (let i = 0; i < n; i++) if (segs[i].t === 'P') { const [x, y] = W2S(segs[i].x, segs[i].y); ctx.fillRect(x - 2, y - 2, 4, 4); }
  }
  if (n > 0 && n < segs.length) {           // Roboter beim Abspielen
    const [x, y, hd] = segEnd(segs[n - 1]); const [sx, sy] = W2S(x, y);
    const r = Math.max(7, plan.settings.cut_width / 2 * sc);
    ctx.save(); ctx.translate(sx, sy); ctx.rotate(-hd);
    ctx.beginPath(); ctx.moveTo(r * 1.4, 0); ctx.lineTo(-r, r); ctx.lineTo(-r, -r); ctx.closePath();
    ctx.fillStyle = '#c77d00'; ctx.fill(); ctx.restore();
  }
  ctx.globalAlpha = 1; ctx.lineCap = 'butt';
}

function drawSim() {
  const sim = S.sim; if (!sim || !sim.log) return;
  const sc = S.view.scale;
  ctx.lineCap = 'round';
  ctx.beginPath();
  for (const e of sim.log) if (e.k === 'mow') pathPoly(e.p, false);
  ctx.lineWidth = Math.max(1, S.plan.settings.cut_width * sc); ctx.strokeStyle = 'rgba(40,110,200,.30)'; ctx.stroke();
  ctx.lineWidth = 1.2; ctx.strokeStyle = '#2860b0'; ctx.stroke();
  ctx.beginPath();
  for (const e of sim.log) if (e.k === 'travel' || e.k === 'shift') pathPoly(e.p, false);
  ctx.lineWidth = 2; ctx.strokeStyle = '#d98a1c'; ctx.setLineDash([5, 3]); ctx.stroke(); ctx.setLineDash([]);
  ctx.beginPath(); for (const l of sim.lost) pathPoly(l, false);
  ctx.lineWidth = 4; ctx.strokeStyle = '#d0352b'; ctx.stroke();
  ctx.strokeStyle = '#d0352b'; ctx.lineWidth = 2;
  for (const e of sim.log) if (e.k === 'hit') {
    const [x, y] = W2S(...e.p);
    ctx.beginPath(); ctx.moveTo(x - 4, y - 4); ctx.lineTo(x + 4, y + 4); ctx.moveTo(x + 4, y - 4); ctx.lineTo(x - 4, y + 4); ctx.stroke();
  }
  ctx.lineCap = 'butt';
}

/** Teile so ordnen, dass jeder an den vorigen grenzt – Start beim Teil, das dem Vorgänger
 *  (vorige Fläche in der Liste bzw. Station) am nächsten liegt. */
function chainOrder(parts, prevPts) {
  const dPoly = (A, B) => Math.min(...A.map(p => nearestOnRing(p, B).d), ...B.map(p => nearestOnRing(p, A).d));
  const rest = parts.slice(), out = [];
  let cur = rest.reduce((best, p) => (!best || dPoly(prevPts, p.boundary) < dPoly(prevPts, best.boundary) ? p : best), null);
  while (cur) {
    out.push(cur); rest.splice(rest.indexOf(cur), 1);
    const touching = rest.filter(p => dPoly(cur.boundary, p.boundary) < 0.05);
    const pool = touching.length ? touching : rest;
    cur = pool.reduce((best, p) => (!best || dPoly(cur.boundary, p.boundary) < dPoly(cur.boundary, best.boundary) ? p : best), null);
  }
  parts.splice(0, parts.length, ...out);
}

/** Fläche entlang der gezeichneten Linie teilen (Geometrie rechnet der Server). */
async function splitArea(line) {
  if (line.length < 2) return toast('Schnittlinie braucht mindestens 2 Punkte', true);
  // Schneidet die Linie die Fläche? (Endpunkt innen oder Kreuzung mit einer Randkante)
  const cross = (p, q, r, s) => {
    const d = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    return d(p, q, r) * d(p, q, s) < 0 && d(r, s, p) * d(r, s, q) < 0;
  };
  const segHits = a => line.some(p => pointInPoly(p, a.boundary)) ||
    line.some((p, i) => i && a.boundary.some((b, j) => cross(line[i - 1], p, b, a.boundary[(j + 1) % a.boundary.length])));
  const sel = S.sel && S.sel.kind === 'area' ? S.project.areas.find(a => a.id === S.sel.id) : null;
  const a = sel && segHits(sel) ? sel : S.project.areas.find(segHits);
  if (!a) return toast('Die Linie schneidet keine Fläche', true);
  try {
    const { parts } = await api('POST', '/api/split', { boundary: a.boundary, holes: a.holes || [], line });
    snapshot();
    const idx = S.project.areas.indexOf(a), base = a.name || 'Fläche';
    chainOrder(parts, idx > 0 ? S.project.areas[idx - 1].boundary : [[0, 0]]);
    const repl = parts.map((p, i) => ({
      id: i ? uid('a') : a.id, name: `${base} ${String.fromCharCode(97 + i)}`,
      boundary: p.boundary, holes: p.holes, lane_angle: a.lane_angle ?? null, strip: false, drawn: true,
    }));
    S.project.areas.splice(idx, 1, ...repl);
    S.draw = null; setMode('edit'); S.sel = { kind: 'area', id: repl.at(-1).id, hole: -1 };
    changed(); autoReplan();
    toast(`${base} in ${parts.length} Teile geteilt. Für einen Streifen: Teil wählen und „Nur längs mähen“ ankreuzen.`, false, 6000);
  } catch (e) { toast(e.message, true, 6000); }
}

// ── Maus & Tastatur ─────────────────────────────────────────────────────────
function setMode(m) {
  if (m === 'mapedit' && !S.mapEdit) { toast('Karte bearbeiten: rechts unter „Slamkit-Karte“ eine gesicherte Karte wählen und „Bearbeiten“', true, 5000); m = 'view'; }
  $('btnModeMap').hidden = !S.mapEdit;
  if (S.draw && m !== S.mode) S.draw = null;
  S.mode = m;
  for (const b of document.querySelectorAll('#toolbar [data-mode]')) b.classList.toggle('active', b.dataset.mode === m);
  if (['area', 'hole', 'transit', 'split'].includes(m)) S.draw = { kind: m, pts: [] };
  $('hint').textContent = MODE_HINT[m]; $('hint').title = MODE_HINT[m];
  cv.style.cursor = m === 'view' || m === 'edit' ? 'grab' : 'crosshair';
  S.hover = null; S.hoverKey = '';
  redraw();
}

function finishDraw() {
  const d = S.draw; if (!d) return;
  const pts = d.pts.map(p => [r3(p[0]), r3(p[1])]);
  const P = S.project;
  if (d.kind === 'split') return splitArea(pts);
  if (d.kind === 'transit') {
    if (pts.length < 2) return toast('Ein Weg braucht mindestens 2 Punkte', true);
    snapshot();
    const t = { id: uid('t'), name: `Weg ${P.transits.length + 1}`, points: pts };
    P.transits.push(t); S.sel = { kind: 'transit', id: t.id };
  } else {
    if (pts.length < 3) return toast('Mindestens 3 Punkte nötig', true);
    if (d.kind === 'area') {
      snapshot();
      const a = { id: uid('a'), name: `Fläche ${P.areas.length + 1}`, boundary: pts, holes: [], lane_angle: null, drawn: true };
      P.areas.push(a); S.sel = { kind: 'area', id: a.id, hole: -1 };
    } else {
      const c = pts.reduce((s, p) => [s[0] + p[0] / pts.length, s[1] + p[1] / pts.length], [0, 0]);
      const a = P.areas.find(a => pointInPoly(c, a.boundary));
      if (!a) return toast('Sperrzone muss innerhalb einer Fläche liegen', true);
      snapshot();
      (a.holes ||= []).push(pts); S.sel = { kind: 'area', id: a.id, hole: a.holes.length - 1 };
    }
  }
  S.draw = null;
  setMode('edit');
  changed();
}

let panStart = null;
cv.addEventListener('contextmenu', e => e.preventDefault());
cv.addEventListener('mousedown', e => {
  if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
  const sx = e.offsetX, sy = e.offsetY, w = S2W(sx, sy);
  const pan = () => { panStart = { sx, sy, ox: S.view.ox, oy: S.view.oy }; cv.style.cursor = 'grabbing'; };
  if (e.button === 1) return pan();
  if (S.mode === 'mapedit') { if (!meDown(e, w)) pan(); return; }
  if (S.draw) {
    if (e.button === 2) return finishDraw();
    if (e.button !== 0) return;
    const pts = S.draw.pts;
    if (S.draw.kind !== 'transit' && pts.length >= 3) {
      const [fx, fy] = W2S(...pts[0]);
      if (Math.hypot(sx - fx, sy - fy) < 9) return finishDraw();
    }
    pts.push(S.draw.kind === 'transit' ? snapPt(w, sx, sy) : w); redraw(); return;
  }
  if (S.mode === 'return' && e.button === 0) {
    api('POST', '/api/return', { project: S.project, point: w }).then(r => {
      if (r.error) { S.ret = null; toast(r.error, true); } else { S.ret = r; toast(`Rückweg ${r.length} m`); }
      redraw();
    }).catch(err => toast(err.message, true));
    return;
  }
  if (S.mode === 'obstacle') {
    const obs = S.project.sim_obstacles ||= [];
    if (e.button === 2) {
      const i = obs.findIndex(o => Math.hypot(o.x - w[0], o.y - w[1]) <= o.r);
      if (i >= 0) { snapshot(); obs.splice(i, 1); changed(); }
      return;
    }
    if (e.button !== 0) return;
    snapshot(); obs.push({ x: r3(w[0]), y: r3(w[1]), r: +$('obsR').value || 0.4 }); changed(); return;
  }
  if (S.mode === 'view' && e.button === 0) {      // Station auch im Ansehen-Modus ziehbar
    const dt = dockTarget(sx, sy);
    if (dt) {
      snapshot();
      S.drag = dt.type === 'dock' ? { dock: true, off: w } : { dockrot: true };
      S.hover = dt; changed(); return;
    }
  }
  if (S.mode === 'edit') {
    const ht = hoverTarget(sx, sy);
    if (ht && (ht.type === 'dock' || ht.type === 'dockrot') && e.button === 0) {
      snapshot();
      S.drag = ht.type === 'dock' ? { dock: true, off: w } : { dockrot: true };
      S.hover = ht; changed(); return;
    }
    if (ht && ht.type !== 'e' && ht.type !== 'dock' && ht.type !== 'dockrot') {
      S.sel = ht.sel;
      const so = selObj();
      if (e.button === 2 && ht.type === 'v') {
        if (so.pts.length <= (so.closed ? 3 : 2)) return toast('Weniger Punkte geht nicht – Element löschen mit Entf', true);
        snapshot(); so.pts.splice(ht.i, 1); S.hover = null; S.hoverKey = ''; changed(); return;
      }
      if (e.button === 0) {
        snapshot();
        let i = ht.i;
        if (ht.type === 'm') { i = ht.i + 1; so.pts.splice(i, 0, [r3(w[0]), r3(w[1])]); }
        S.drag = { i }; S.hover = { sel: S.sel, type: 'v', i }; cv.style.cursor = 'move';
        changed(); return;
      }
    }
  }
  if (e.button === 2) return pan();
  if (e.button !== 0) return;
  const hit = pick(w);
  if (hit) { S.sel = hit; refreshSide(); redraw(); if (S.mode === 'view') pan(); return; }
  if (S.sel && S.mode === 'edit') { S.sel = null; refreshSide(); }
  pan();
});
window.addEventListener('mousemove', e => {
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  if (panStart) {
    S.view.ox = panStart.ox + sx - panStart.sx; S.view.oy = panStart.oy + sy - panStart.sy; redraw();
  } else if (S.meStroke) {
    meMove(e, S2W(sx, sy));
  } else if (S.drag && S.drag.dock) {
    // Station verschieben = alles andere entgegengesetzt verschieben; Ansicht so nachführen,
    // dass der Garten stehen bleibt und nur die Station der Maus folgt
    const w = S2W(sx, sy), d = [r3(w[0] - S.drag.off[0]), r3(w[1] - S.drag.off[1])];
    if (d[0] || d[1]) {
      translateProject(-d[0], -d[1]);
      S.view.ox += d[0] * S.view.scale; S.view.oy -= d[1] * S.view.scale;
      S.planStale = !!S.plan; redraw();
    }
  } else if (S.drag && S.drag.dockrot) {
    const w = S2W(sx, sy);
    let deg = Math.atan2(w[1], w[0]) * 180 / Math.PI;
    if (!e.shiftKey) deg = Math.round(deg / 5) * 5;      // 5°-Raster, Umschalt = frei
    S.project.dock.yaw = Math.round(deg * Math.PI / 180 * 1e6) / 1e6;
    S.planStale = !!S.plan; refreshDockField(); redraw();
  } else if (S.drag) {
    const so = selObj(); const w = S2W(sx, sy);
    if (so) {
      const end = S.sel.kind === 'transit' && (S.drag.i === 0 || S.drag.i === so.pts.length - 1);
      const q = end ? snapPt(w, sx, sy) : w;
      so.pts[S.drag.i] = [r3(q[0]), r3(q[1])]; S.planStale = !!S.plan; redraw();
    }
  }
  if (e.target === cv && !panStart && !S.drag) updateHover(sx, sy);
  if (e.target === cv) {
    S.mouse = [sx, sy];
    const w = S2W(sx, sy);
    $('coords').textContent = `x ${w[0].toFixed(2)} m   y ${w[1].toFixed(2)} m   (${S.view.scale.toFixed(0)} px/m)`;
    if (S.draw) redraw();
  }
});
window.addEventListener('mouseup', e => {
  if (panStart) panStart = null;
  if (S.meStroke) meUp();
  if (S.drag) { S.drag = null; refreshSide(); }
  const r = cv.getBoundingClientRect();
  updateHover(e.clientX - r.left, e.clientY - r.top);
});
cv.addEventListener('mouseleave', () => { if (S.hover) { S.hover = null; S.hoverKey = ''; redraw(); } });

/** Mauszeiger und Hervorhebung je nach Ziel unter der Maus. */
function updateHover(sx, sy) {
  let cur = 'crosshair', hv = null;
  if (S.mode === 'edit') {
    hv = hoverTarget(sx, sy);
    cur = !hv ? 'grab' : hv.type === 'v' || hv.type === 'dock' ? 'move'
      : hv.type === 'dockrot' ? 'alias' : hv.type === 'm' ? 'copy' : 'pointer';
  } else if (S.mode === 'view') {
    hv = dockTarget(sx, sy);
    cur = hv ? (hv.type === 'dock' ? 'move' : 'alias') : pick(S2W(sx, sy)) ? 'pointer' : 'grab';
  } else if (S.mode === 'obstacle') {
    const w = S2W(sx, sy);
    cur = (S.project.sim_obstacles || []).some(o => Math.hypot(o.x - w[0], o.y - w[1]) <= o.r) ? 'not-allowed' : 'crosshair';
  }
  if (panStart) cur = 'grabbing';
  if (cv.style.cursor !== cur) cv.style.cursor = cur;
  const key = hv ? JSON.stringify([hv.sel || null, hv.type, hv.i]) : '';
  if (key !== S.hoverKey) {
    S.hoverKey = key; S.hover = hv; redraw();
    const dockHint = hv && (hv.type === 'dock' || hv.type === 'dockrot');
    $('hint').textContent = dockHint
      ? 'Ladestation: ziehen = verschieben (Flächen und Wege bleiben, wo sie sind) · Pfeilspitze ziehen = Ausfahrrichtung'
      : MODE_HINT[S.mode];
  }
}
/** Station oder ihr Drehgriff unter der Maus? */
function dockTarget(sx, sy) {
  const [dx, dy] = W2S(0, 0), yaw = dockYaw();
  if (Math.hypot(sx - dx - DOCK_ARROW * Math.cos(yaw), sy - dy + DOCK_ARROW * Math.sin(yaw)) < HIT_V) return { type: 'dockrot' };
  if (Math.hypot(sx - dx, sy - dy) < HIT_V + 2) return { type: 'dock' };
  return null;
}
cv.addEventListener('dblclick', e => { if (S.draw) { S.draw.pts.pop(); finishDraw(); } e.preventDefault(); });
cv.addEventListener('wheel', e => {
  e.preventDefault();
  const f = Math.exp(-e.deltaY * 0.0015), sx = e.offsetX, sy = e.offsetY;
  const ns = Math.max(1, Math.min(2000, S.view.scale * f)), k = ns / S.view.scale;
  S.view.ox = sx - (sx - S.view.ox) * k; S.view.oy = sy - (sy - S.view.oy) * k; S.view.scale = ns;
  redraw();
}, { passive: false });

window.addEventListener('keydown', e => {
  const typing = ['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName);
  if (e.ctrlKey && e.key.toLowerCase() === 's') { e.preventDefault(); return saveProject(); }
  if (e.ctrlKey && e.key === 'Enter') { e.preventDefault(); return doPlan(); }
  if (typing) return;
  if (S.mode === 'mapedit') {
    if (e.ctrlKey && e.key.toLowerCase() === 'z') { e.preventDefault(); return meUndo(); }
    const k = e.key.toLowerCase();
    if (k === 'p') return meSeg('meTool', 'brush');
    if (k === 'l') return meSeg('meTool', 'line');
    if (k === '1' || k === '2' || k === '3') return meSeg('meVal', { 1: 129, 2: 127, 3: 0 }[k]);
  }
  if (e.ctrlKey && e.key.toLowerCase() === 'z') { e.preventDefault(); return undo(); }
  if (e.ctrlKey && e.key.toLowerCase() === 'y') { e.preventDefault(); return redo(); }
  if (S.draw) {
    if (e.key === 'Enter') return finishDraw();
    if (e.key === 'Escape') { S.draw.pts = []; return setMode('edit'); }
    if (e.key === 'Backspace') { S.draw.pts.pop(); return redraw(); }
  }
  if (e.key === 'Delete' && S.sel) return deleteSel();
  if (e.key === 'Escape') { S.sel = null; refreshSide(); return redraw(); }
  const keys = { v: 'view', e: 'edit', f: 'area', s: 'hole', w: 'transit', h: 'obstacle', t: 'split', r: 'return' };
  if (keys[e.key.toLowerCase()] && !e.ctrlKey) return setMode(keys[e.key.toLowerCase()]);
  if (e.key === '0') fitView();
});

// ── Seitenleiste ────────────────────────────────────────────────────────────
function deleteSel() {
  const s = S.sel; if (!s) return;
  snapshot();
  const P = S.project;
  if (s.kind === 'transit') P.transits = P.transits.filter(t => t.id !== s.id);
  else if (s.hole >= 0) P.areas.find(a => a.id === s.id).holes.splice(s.hole, 1);
  else P.areas = P.areas.filter(a => a.id !== s.id);
  S.sel = null; changed();
}

function refreshSide() {
  const P = S.project, ul = $('itemList');
  ul.innerHTML = '';
  const isSel = (k, id, h = -1) => S.sel && S.sel.kind === k && S.sel.id === id && (k === 'transit' || S.sel.hole === h);
  const li = (html, sel, onclick) => {
    const el = document.createElement('li'); el.innerHTML = html; if (sel) el.classList.add('sel');
    el.addEventListener('click', ev => { if (ev.target.tagName !== 'BUTTON') onclick(); });
    ul.appendChild(el); return el;
  };
  P.areas.forEach((a, i) => {
    const el = li(`<span class="sw" style="background:${AREA_COLORS[i % AREA_COLORS.length]}"></span>
      <span class="nm">${i + 1}. ${esc(a.name || a.id)}${a.strip ? ' <span class="meta">(Streifen)</span>' : ''}${a.schedule === 'monthly' ? ' <span class="meta">(optional)</span>' : ''}</span><span class="meta">${polyArea(a.boundary).toFixed(1)} m²</span>
      <button data-up title="früher mähen">▲</button><button data-dn title="später mähen">▼</button>`,
      isSel('area', a.id), () => select({ kind: 'area', id: a.id, hole: -1 }));
    el.querySelector('[data-up]').onclick = () => moveArea(i, -1);
    el.querySelector('[data-dn]').onclick = () => moveArea(i, +1);
    (a.holes || []).forEach((h, j) => li(`<span class="sw" style="border:2px dashed #b3261e"></span>
      <span class="nm">&nbsp;&nbsp;Sperrzone ${j + 1}</span><span class="meta">${polyArea(h).toFixed(1)} m²</span>`,
      isSel('area', a.id, j), () => select({ kind: 'area', id: a.id, hole: j })));
  });
  P.transits.forEach(t => li(`<span class="sw" style="background:#8a5a2b"></span><span class="nm">${esc(t.name || t.id)}</span>
    <span class="meta">${polyLen(t.points).toFixed(1)} m</span>`, isSel('transit', t.id), () => select({ kind: 'transit', id: t.id })));
  if (!P.areas.length && !P.transits.length) ul.innerHTML = '<li class="small">Noch nichts – Werkzeug „Fläche“ wählen oder Beispiel laden.</li>';

  const so = selObj();
  $('selBox').hidden = !so;
  if (so) {
    const isArea = S.sel.kind === 'area' && S.sel.hole < 0;
    $('selName').value = S.sel.kind === 'area' && S.sel.hole >= 0 ? `Sperrzone ${S.sel.hole + 1}` : (so.obj.name || '');
    $('selName').disabled = S.sel.kind === 'area' && S.sel.hole >= 0;
    $('selAngleRow').hidden = !isArea;
    $('selStripRow').hidden = !isArea;
    $('selSchedRow').hidden = !isArea;
    $('selSched').value = isArea && so.obj.schedule === 'monthly' ? 'monthly' : 'weekly';
    $('selStrip').checked = isArea && !!so.obj.strip;
    $('selAngle').placeholder = isArea && so.obj.strip ? 'Längsachse' : 'automatisch';
    if (document.activeElement !== $('selAngle')) $('selAngle').value = isArea && so.obj.lane_angle != null ? so.obj.lane_angle : '';
    $('selInfo').textContent = `${so.pts.length} Punkte · ` +
      (so.closed ? `Fläche ${polyArea(so.pts).toFixed(1)} m², Umfang ${polyLen(so.pts, true).toFixed(1)} m` : `Länge ${polyLen(so.pts).toFixed(1)} m`);
  }

  // Einstellungen
  for (const inp of document.querySelectorAll('[data-set]')) {
    const k = inp.dataset.set, v = P.settings?.[k];
    if (document.activeElement !== inp) inp.value = v == null ? (inp.type === 'time' ? S.defaults[k] ?? '' : '') : v;
    const d = S.defaults[k];
    inp.placeholder = d == null ? 'auto' : String(d);
  }

  refreshDockField();

  // Simulation: Flächenauswahl
  const sa = $('simArea'), cur = sa.value;
  sa.innerHTML = P.areas.map(a => `<option value="${a.id}">${esc(a.name || a.id)}</option>`).join('');
  if (P.areas.some(a => a.id === cur)) sa.value = cur;

  showPlanStats();
}
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
function select(sel) { S.sel = sel; refreshSide(); redraw(); }
function moveArea(i, d) {
  const A = S.project.areas, j = i + d;
  if (j < 0 || j >= A.length) return;
  snapshot(); [A[i], A[j]] = [A[j], A[i]]; changed();
}

$('selName').addEventListener('change', e => {
  const so = selObj(); if (!so || (S.sel.kind === 'area' && S.sel.hole >= 0)) return;
  const name = e.target.value.trim();   // vor snapshot() lesen – snapshot zeichnet die Felder neu
  snapshot(); so.obj.name = name; changed();
});
$('selAngle').addEventListener('input', e => {
  const so = selObj(); if (!so) return;
  const v = e.target.value === '' ? null : +e.target.value;
  if (v !== null && !Number.isFinite(v)) return;
  if (so.obj.lane_angle === v) return;
  snapshot(); so.obj.lane_angle = v; changed(); autoReplan();
});
$('selSched').addEventListener('change', e => {
  const so = selObj(); if (!so || S.sel.kind !== 'area' || S.sel.hole >= 0) return;
  const v = e.target.value;
  snapshot(); so.obj.schedule = v; changed(); autoReplan();
});
$('selStrip').addEventListener('change', e => {
  const so = selObj(); if (!so || S.sel.kind !== 'area' || S.sel.hole >= 0) return;
  const v = e.target.checked;
  snapshot(); so.obj.strip = v; changed(); autoReplan();
});
$('btnSimplify').onclick = () => {
  const so = selObj(); if (!so) return;
  const tol = +$('simpTol').value || 0.05, before = so.pts.length;
  let out = so.closed ? simplifyDP([...so.pts, so.pts[0]], tol).slice(0, -1) : simplifyDP(so.pts, tol);
  if (out.length < (so.closed ? 3 : 2)) return toast('Toleranz zu groß', true);
  snapshot(); so.pts.splice(0, so.pts.length, ...out); changed();
  toast(`${before} → ${out.length} Punkte`);
};
$('btnDelSel').onclick = deleteSel;
$('btnOrder').onclick = () => busy($('btnOrder'), async () => {
  if (S.project.areas.length < 2) return;
  const { order } = await api('POST', '/api/order', S.project);
  const byId = Object.fromEntries(S.project.areas.map(a => [a.id, a]));
  const next = order.map(id => byId[id]).filter(Boolean);
  if (next.every((a, i) => a === S.project.areas[i])) return toast('Reihenfolge ist schon optimal');
  snapshot(); S.project.areas = next; changed(); autoReplan();
  toast('Reihenfolge: ' + next.map(a => a.name).join(' → '));
});
$('dockYaw').addEventListener('input', e => {
  const v = +e.target.value;
  if (e.target.value === '' || !Number.isFinite(v)) return;
  snapshot(); (S.project.dock ||= { x: 0, y: 0, yaw: 0 }).yaw = Math.round(v * Math.PI / 180 * 1e6) / 1e6; changed(); autoReplan();
});
for (const inp of document.querySelectorAll('[data-set]')) {
  inp.addEventListener('change', () => {
    const raw = inp.value;          // vor snapshot() lesen – snapshot zeichnet die Felder neu
    const isTime = inp.type === 'time';
    const v = raw === '' ? null : isTime ? raw : +raw;
    if (v !== null && (isTime ? !/^\d\d:\d\d$/.test(v) : !Number.isFinite(v))) return;
    const lo = inp.min === '' ? -Infinity : +inp.min, hi = inp.max === '' ? Infinity : +inp.max;
    if (v !== null && !isTime && (v < lo || v > hi)) {
      toast(`Erlaubt: ${inp.min} bis ${inp.max} ${inp.nextElementSibling?.textContent || ''}`, true);
      inp.value = S.project.settings?.[inp.dataset.set] ?? ''; return;
    }
    snapshot();
    const s = S.project.settings ||= {};
    if (v === null) delete s[inp.dataset.set]; else s[inp.dataset.set] = v;
    changed(); buildVariantButtons();
    if (!/_days$|_time$/.test(inp.dataset.set)) autoReplan();     // Zeitplan ändert die Pfade nicht
  });
}
for (const cb of document.querySelectorAll('[data-layer]')) {
  cb.addEventListener('change', () => { S.layers[cb.dataset.layer] = cb.checked; redraw(); });
}
for (const b of document.querySelectorAll('#toolbar [data-mode]')) b.onclick = () => setMode(b.dataset.mode);
$('btnUndo').onclick = undo; $('btnRedo').onclick = redo; $('btnFit').onclick = fitView;

// ── Projekte ────────────────────────────────────────────────────────────────
async function refreshProjectList() {
  try {
    const list = await api('GET', '/api/projects');
    $('projList').innerHTML = list.map(p => `<option value="${esc(p.name)}">${esc(p.modified)}</option>`).join('');
  } catch (e) { toast(e.message, true); }
}
function migrate(p) {
  const s = p.settings || {};
  if (s.overlap != null && s.overlap_pct == null) {        // früher: Überlappung in Metern
    s.overlap_pct = Math.round(1000 * s.overlap / (s.cut_width || S.defaults.cut_width || 0.3)) / 10;
  }
  delete s.overlap;
  return p;
}
function loadInto(project, name) {
  S.project = migrate(Object.assign(emptyProject(), project));
  S.name = name || ''; $('projName').value = S.name;
  S.plan = null; S.plans = null; S.sim = null; S.sel = null; S.hist = []; S.fut = [];
  setMode('view');
  $('progress').max = 0; $('progress').value = 0;
  setClean(); refreshSide(); fitView();
  if (name) store.set('last', name);
}
const okToDiscard = () => !S.dirty || confirm('Ungespeicherte Änderungen verwerfen?');

async function saveProject() {
  const name = $('projName').value.trim();
  if (!name) { $('projName').focus(); return toast('Bitte einen Projektnamen eingeben', true); }
  await busy($('btnSave'), async () => {
    if (name !== S.name) {          // anderes, schon vorhandenes Projekt nicht stillschweigend ersetzen
      const exists = await fetch('/api/projects/' + encodeURIComponent(name)).then(r => r.ok).catch(() => false);
      if (exists && !confirm(`Projekt „${name}“ gibt es schon. Überschreiben?\n(Zum Bearbeiten erst mit „Laden“ öffnen.)`)) return;
    }
    await api('PUT', '/api/projects/' + encodeURIComponent(name), S.project);
    S.name = name; setClean(); store.set('last', name);
    toast(`Gespeichert: ${name}`); refreshProjectList();
  });
}
$('btnSave').onclick = saveProject;
$('btnLoad').onclick = () => busy($('btnLoad'), async () => {
  const name = $('projName').value.trim();
  if (!name) return toast('Projektname eingeben oder aus der Liste wählen', true);
  if (!okToDiscard()) return;
  loadInto(await api('GET', '/api/projects/' + encodeURIComponent(name)), name);
  toast(`Geladen: ${name}`);
});
$('btnNew').onclick = () => { if (okToDiscard()) { loadInto(emptyProject(), ''); setMode('area'); } };
$('btnDelProj').onclick = () => busy($('btnDelProj'), async () => {
  const name = $('projName').value.trim();
  if (!name || !confirm(`Projekt „${name}“ auf dem PC löschen?`)) return;
  await api('DELETE', '/api/projects/' + encodeURIComponent(name));
  toast('Gelöscht'); refreshProjectList();
});
$('btnSample').onclick = () => busy($('btnSample'), async () => {
  if (!okToDiscard()) return;
  loadInto(await api('GET', '/api/sample'), '');
  S.dirty = true; $('dirty').hidden = false;
});
function download(name, obj) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 1)], { type: 'application/json' }));
  a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$('btnExport').onclick = () => download(($('projName').value.trim() || 'projekt') + '.json', S.project);
$('btnImport').onclick = () => $('fileImport').click();
$('fileImport').onchange = async e => {
  const f = e.target.files[0]; e.target.value = '';
  if (!f || !okToDiscard()) return;
  try {
    const p = JSON.parse(await f.text());
    if (!Array.isArray(p.areas)) throw new Error('Keine Projektdatei (areas fehlt)');
    loadInto(p, f.name.replace(/\.json$/i, '')); S.dirty = true; $('dirty').hidden = false;
  } catch (err) { toast('Import fehlgeschlagen: ' + err.message, true); }
};
window.addEventListener('beforeunload', e => { if (S.dirty) { e.preventDefault(); e.returnValue = ''; } });

// ── Planung ─────────────────────────────────────────────────────────────────
function projectForPlan() {
  const p = JSON.parse(JSON.stringify(S.project));
  p.settings = Object.assign({}, p.settings, { order: p.areas.map(a => a.id) });
  return p;
}
let replanTimer = 0;
function autoReplan() {            // vorhandenen Plan nach Einstellungsänderung neu rechnen
  if (!S.plan) return;
  clearTimeout(replanTimer); replanTimer = setTimeout(doPlan, 500);
}
async function doPlan() {
  clearTimeout(replanTimer);
  if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
  await busy($('btnPlan'), async () => {
    if (!S.project.areas.length) throw new Error('Keine Flächen vorhanden');
    S.plans = (await api('POST', '/api/plan', projectForPlan())).variants;
    if ((S.variant || 0) >= S.plans.length) S.variant = 0;
    S.plan = S.plans[S.variant || 0];
    buildVariantButtons();
    S.planStale = false; S.sim = null;
    $('progress').max = S.plan.segments.length; $('progress').value = S.plan.segments.length;
    showPlanStats(); redraw();
    const errs = S.plan.warnings.filter(w => w.startsWith('FEHLER'));
    if (errs.length) toast(errs[0], true, 9000);
  });
}
$('btnPlan').onclick = doPlan;
$('btnExportPlan').onclick = () => S.plans ? download(($('projName').value.trim() || 'projekt') + '.plan.json', { variants: S.plans }) : toast('Erst planen', true);
/** Woche A/B anzeigen (beide Varianten sind schon gerechnet). */
const VARIANT_LABEL = { A: 'A', B: 'B (+90°)', MA: 'Optional A', MB: 'Optional B (+90°)' };
const setting = k => S.project.settings?.[k] ?? S.defaults[k];
function buildVariantButtons() {
  const seg = $('varSeg'), plans = S.plans || [{ variant: 'A' }, { variant: 'B' }];
  seg.innerHTML = plans.map((p, i) => `<button data-v="${i}" class="${i === (S.variant || 0) ? 'on' : ''}">${VARIANT_LABEL[p.variant] || p.variant}</button>`).join('');
  for (const b of seg.querySelectorAll('button')) b.onclick = () => showVariant(+b.dataset.v);
  const d = k => setting(k);
  $('varHint').textContent = `Roboter: regelmäßig alle ${d('mow_every_days')} Tage um ${d('mow_time')} Uhr (A↔B alle ${d('turn_every_days')} Tage)`
    + (plans.some(p => p.variant.startsWith('M'))
      ? `; optional alle ${d('optional_every_days')} Tage um ${d('optional_time')} Uhr (Richtung alle ${d('optional_turn_every_days')} Tage).` : '.');
}
function showVariant(v) {
  S.variant = v;
  for (const b of $('varSeg').querySelectorAll('button')) b.classList.toggle('on', +b.dataset.v === v);
  if (!S.plans) return;
  S.plan = S.plans[v]; S.sim = null;
  $('progress').max = S.plan.segments.length; $('progress').value = S.plan.segments.length;
  showPlanStats(); redraw();
}
buildVariantButtons();

function showPlanStats() {
  const el = $('planStats'), p = S.plan;
  if (!p) { el.innerHTML = '<span class="small">Noch nicht geplant.</span>'; return; }
  const st = p.stats, rows = [
    ['Mähstrecke', `${st.mow_m} m`], ['Leerfahrt', `${st.travel_m} m`],
    ['Drehungen auf der Stelle', st.pivots], ['Geschätzte Dauer', `${st.time_min} min`],
    ['Längster Rückweg (Akku-Reserve)', st.return_max ? `${st.return_max.length_m} m` : '–'],
    ['Segmente', st.segments], ['Rechenzeit', `${st.compute_s} s`]];
  let html = (S.planStale ? '<div class="warn">Plan veraltet – Projekt wurde geändert.</div>' : '') +
    '<table>' + rows.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('') + '</table>';
  html += '<table style="margin-top:6px">' + Object.values(st.areas).map(a =>
    `<tr><td>${esc(a.name)}</td><td>${a.coverage_pct ?? '–'} % · ${a.lanes} Bahnen · ${a.lane_angle_deg}° · ${a.strip ? (a.auto_strip ? 'schmal → automatisch längs' : 'Streifen, nur längs') : a.headland_laps + ' Runden'}${a.strips ? ` · ${a.strips} Streifen längs` : ''}</td></tr>`).join('') + '</table>';
  if (p.warnings.length) html += p.warnings.map(w => `<div class="warn${w.startsWith('FEHLER') ? ' err' : ''}">⚠ ${esc(w)}</div>`).join('');
  el.innerHTML = html;
}
$('progress').addEventListener('input', redraw);
$('btnPlay').onclick = () => {
  if (!S.plan) return;
  if (S.playing) { S.playing = false; $('btnPlay').textContent = '▶'; return; }
  const pr = $('progress'), total = +pr.max;
  if (+pr.value >= total) pr.value = 0;
  S.playing = true; $('btnPlay').textContent = '⏸';
  const step = Math.max(1, Math.round(total / 900));
  (function tick() {
    if (!S.playing) return;
    pr.value = Math.min(total, +pr.value + step); redraw();
    if (+pr.value >= total) { S.playing = false; $('btnPlay').textContent = '▶'; return; }
    requestAnimationFrame(tick);
  })();
};

// ── Simulation ──────────────────────────────────────────────────────────────
$('btnSim').onclick = () => busy($('btnSim'), async () => {
  if (!S.plan || S.planStale) await doPlan();
  if (!S.plan) return;
  const area = $('simArea').value;
  S.sim = await api('POST', '/api/simulate', { plan: S.plan, area, obstacles: S.project.sim_obstacles || [] });
  if (S.sim.error) throw new Error(S.sim.error);
  const s = S.sim.stats;
  $('simStats').innerHTML = `<table>
    <tr><td>Bahnlänge</td><td>${s.lane_m} m</td></tr><tr><td>Gemäht</td><td>${s.mowed_m} m</td></tr>
    <tr><td>Nicht erreichbar (Hindernis)</td><td>${s.lost_m} m</td></tr>
    <tr><td>Hindernis bemerkt</td><td>${s.hits}×</td></tr><tr><td>Wechsel-/Leerfahrt</td><td>${s.travel_m} m</td></tr></table>
    <div class="small">Blau = gemäht, orange = Wechsel/Leerfahrt, rot = verloren, ✕ = Hindernis bemerkt. Randrunden werden nicht simuliert.</div>`;
  $('progress').value = 0; redraw();
});
$('btnObsClear').onclick = () => { if ((S.project.sim_obstacles || []).length) { snapshot(); S.project.sim_obstacles = []; changed(); } };

// ── Roboter ─────────────────────────────────────────────────────────────────
const robot = () => ({ host: $('robHost').value.trim(), port: +$('robPort').value });
for (const id of ['robHost', 'robPort']) {
  $(id).value = store.get(id, $(id).value);
  $(id).addEventListener('change', () => store.set(id, $(id).value));
}
$('btnRobGet').onclick = () => busy($('btnRobGet'), async () => {
  const r = await api('POST', '/api/robot/recordings', robot());
  snapshot();
  S.project.areas = (r.areas || []).map(a => ({ lane_angle: null, holes: [], ...a }));
  S.project.transits = r.transits || [];
  if (r.dock_in_map) S.project.dock_in_map = r.dock_in_map;
  changed(); fitView();
  toast(`${S.project.areas.length} Flächen, ${S.project.transits.length} Wege vom Roboter übernommen`);
});
$('btnRobSend').onclick = () => busy($('btnRobSend'), async () => {
  if (!S.plan || S.planStale) await doPlan();
  const r = await api('POST', '/api/robot/plan', { ...robot(), plans: S.plans, project: projectForPlan(), id: $('projName').value.trim() || undefined });
  toast(`Pläne ${r.variants.join(' + ')}, Zeitplan und Rückweg-Netz übertragen (${r.segments} Segmente). ${r.robot?.msg || ''}`, false, 7000);
});

// ── Slamkit-Karte ───────────────────────────────────────────────────────────
// Zellen: 0 = unbekannt (durchsichtig), 1..127 = frei (hell), 128..255 = belegt (dunkel).
// Daten kommen zeilenweise (Y außen ab real_y, X innen ab real_x); Bildzeile 0 = größtes Y.
S.slamMap = null;
// Farben: frei weiß (Hintergrund) bzw. kräftig orange (Bearbeiten), belegt fast schwarz
const MAP_FREE = 'rgba(255,255,255,0.59)', MAP_FREE_EDIT = 'rgba(255,120,0,0.85)', MAP_OCC = 'rgba(25,25,25,0.9)';
function buildMapImage(m, edit = false) {
  const raw = Uint8Array.from(atob(m.cells), c => c.charCodeAt(0));
  const w = m.dimension_x, h = m.dimension_y, cv2 = document.createElement('canvas');
  cv2.width = w; cv2.height = h;
  const c2 = cv2.getContext('2d'), img = c2.createImageData(w, h);
  for (let i = 0; i < w; i++) for (let j = 0; j < h; j++) {
    const v = raw[j * w + i], o = ((h - 1 - j) * w + i) * 4;
    if (v === 0) continue;                                     // unbekannt: durchsichtig
    if (v < 128 && edit) { img.data[o] = 255; img.data[o + 1] = 120; img.data[o + 2] = 0; img.data[o + 3] = 217; }
    else if (v < 128) { img.data[o] = img.data[o + 1] = img.data[o + 2] = 255; img.data[o + 3] = 150; }
    else { img.data[o] = img.data[o + 1] = img.data[o + 2] = 25; img.data[o + 3] = 230; }
  }
  c2.putImageData(img, 0, 0);
  return { ...m, canvas: cv2, c2, raw };
}
function paintCell(m, i, j, v) {
  if (i < 0 || j < 0 || i >= m.dimension_x || j >= m.dimension_y) return;
  m.raw[j * m.dimension_x + i] = v;
  const y = m.dimension_y - 1 - j;
  m.c2.clearRect(i, y, 1, 1);
  if (v === 0) return;
  m.c2.fillStyle = v >= 128 ? MAP_OCC : S.mapEdit ? MAP_FREE_EDIT : MAP_FREE;
  m.c2.fillRect(i, y, 1, 1);
}
/** Kartengröße beim Upload (Planer-Koordinaten): Flächen, Wege, Station + Rand, mindestens die jetzige Karte. */
function mapBounds() {
  const P = S.project, pts = [[0, 0], ...P.areas.flatMap(a => a.boundary), ...P.transits.flatMap(t => t.points)];
  if (pts.length < 2) return null;
  const mg = setting('map_margin') ?? 2;
  let x0 = Math.min(...pts.map(p => p[0])) - mg, y0 = Math.min(...pts.map(p => p[1])) - mg;
  let x1 = Math.max(...pts.map(p => p[0])) + mg, y1 = Math.max(...pts.map(p => p[1])) + mg;
  const m = S.slamMap, d = P.dock_in_map || { x: 0, y: 0 };
  if (m) {
    x0 = Math.min(x0, m.real_x - d.x); y0 = Math.min(y0, m.real_y - d.y);
    x1 = Math.max(x1, m.real_x + m.dimension_x * m.resolution - d.x); y1 = Math.max(y1, m.real_y + m.dimension_y * m.resolution - d.y);
  }
  return [x0, y0, x1, y1];
}
function drawMapBounds() {
  const b = mapBounds(); if (!b) return;
  const [sx0, sy1] = W2S(b[0], b[3]), [sx1, sy0] = W2S(b[2], b[1]);
  ctx.save(); ctx.setLineDash([10, 6]); ctx.lineWidth = 1.5; ctx.strokeStyle = 'rgba(120,120,120,.8)';
  ctx.strokeRect(sx0, sy1, sx1 - sx0, sy0 - sy1);
  ctx.setLineDash([]); ctx.fillStyle = 'rgba(90,90,90,.9)'; ctx.font = '11px system-ui';
  ctx.fillText(`Slamkit-Karte beim Upload: ${(b[2] - b[0]).toFixed(1)} × ${(b[3] - b[1]).toFixed(1)} m`, sx0 + 4, sy1 - 5);
  ctx.restore();
}
function drawSlamMap() {
  drawMapBounds();
  const m = S.slamMap;
  if (!m || !$('mapShow').checked) return;
  const d = S.project.dock_in_map || { x: 0, y: 0 };
  const [x0, y1] = W2S(m.real_x - d.x, m.real_y + m.dimension_y * m.resolution - d.y);
  const sz = m.resolution * S.view.scale;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(m.canvas, x0, y1, m.dimension_x * sz, m.dimension_y * sz);
  ctx.imageSmoothingEnabled = true;
}
async function loadSlamMap(quiet) {
  if (S.mapEdit) return;                 // beim Bearbeiten nicht von der Live-Karte überschreiben
  try {
    S.slamMap = buildMapImage(await api('GET', '/api/slamkit/map'));
    const m = S.slamMap;
    $('mapInfo').textContent = `Karte ${(m.dimension_x * m.resolution).toFixed(1)} × ${(m.dimension_y * m.resolution).toFixed(1)} m, `
      + `${m.resolution * 100} cm je Zelle` + (S.project.dock_in_map ? '' : ' – Station noch nicht eingemessen, Lage daher ungefähr');
    redraw();
  } catch (e) { if (!quiet) toast('Karte laden: ' + e.message, true); }
}
async function refreshMapList() {
  try {
    const c = await api('GET', '/api/slamkit/current');
    S.mapping = !!c.mapping;
    $('btnMapping').textContent = S.mapping ? 'Kartieren beenden (Karte sichern)' : 'Kartieren starten';
    $('btnMapping').classList.toggle('danger', S.mapping);
    $('mappingInfo').textContent = S.mapping ? 'Kartiert – Roboter durch die Flächen fahren' : '';
    $('mapCurrent').textContent = c.name ? `Im Slamkit: „${c.name}“ – wird beim Start automatisch geladen`
      : 'Im Slamkit: neue, noch nicht gesicherte Karte – beim Start wird nichts geladen';
  } catch { /* Server alt */ }
  try {
    const list = await api('GET', '/api/slamkit/maps');
    $('mapList').innerHTML = list.length ? list.map(m => `<option value="${esc(m.name)}">${esc(m.name)} (${esc(m.modified)})</option>`).join('')
      : '<option value="">– noch keine –</option>';
  } catch { /* Server alt */ }
}
$('mapShow').addEventListener('change', () => { store.set('mapShow', $('mapShow').checked ? '1' : ''); if ($('mapShow').checked && !S.slamMap) loadSlamMap(); redraw(); });
$('btnMapLoad').onclick = () => busy($('btnMapLoad'), () => loadSlamMap());
$('btnMapSave').onclick = () => busy($('btnMapSave'), async () => {
  const base = ($('projName').value.trim() || 'Karte').replace(/[^\w\- äöüÄÖÜß.]/g, '');
  const name = `${base} ${new Date().toLocaleString('de-DE').replace(/[,:]/g, '-').replace(/\s+/g, ' ')}`;
  const r = await api('POST', '/api/slamkit/map/save', { name });
  toast(`Sicherung angelegt: „${r.name}“ (${r.size_m[0]} × ${r.size_m[1]} m)`);
  refreshMapList();
});
$('btnMapSend').onclick = () => busy($('btnMapSend'), async () => {
  const name = $('mapList').value;
  if (!name) return toast('Keine gesicherte Karte ausgewählt', true);
  const d = S.project.dock_in_map;
  if (!confirm(`Sicherung „${name}“ wiederherstellen?\n\nDie aktuelle Karte im Slamkit wird ÜBERSCHRIEBEN. Danach lokalisiert `
    + `sich der Roboter neu – er sollte dafür in der Station stehen` + (d ? '.' : ' (Station ist nicht eingemessen, es wird (0, 0) angenommen).'))) return;
  toast('Karte wird gesendet, Roboter lokalisiert sich … (bis 1 Minute)', false, 60000);
  const r = await api('POST', '/api/slamkit/map/send', { name, x: d ? d.x : 0, y: d ? d.y : 0, yaw: d ? d.yaw || 0 : 0 });
  toast(`Sicherung geladen. Lokalisierungsqualität: ${r.quality}`, !(r.quality >= 50), 8000); refreshMapList();
  loadSlamMap(true);
});
// ── Karte von Hand bearbeiten ───────────────────────────────────────────────
S.mapEdit = null;            // { name, hist: [Uint8Array], dirty }
S.meStroke = null;           // laufender Strich: { last: [i, j] } bzw. Linie { a: [x, y], b: [x, y] }
const meVal = () => +document.querySelector('#meVal .on').dataset.v;
const meTool = () => document.querySelector('#meTool .on').dataset.v;
function meSeg(id, v) { for (const b of document.querySelectorAll(`#${id} button`)) b.classList.toggle('on', b.dataset.v === String(v)); }
for (const id of ['meTool', 'meVal']) for (const b of document.querySelectorAll(`#${id} button`)) b.onclick = () => meSeg(id, b.dataset.v);
function meSizeInfo() { if (S.slamMap) $('meSizeM').textContent = `= ${Math.round(+$('meSize').value * S.slamMap.resolution * 100)} cm`; }
$('meSize').addEventListener('input', meSizeInfo);
/** Planer-Koordinate → Kartenzelle (gleiche Lage wie drawSlamMap). */
function meCell(w) {
  const m = S.slamMap, d = S.project.dock_in_map || { x: 0, y: 0 };
  return [Math.floor((w[0] + d.x - m.real_x) / m.resolution), Math.floor((w[1] + d.y - m.real_y) / m.resolution)];
}
function meDab(i, j) {
  const n = Math.max(1, Math.min(20, +$('meSize').value || 1)), o = Math.floor((n - 1) / 2), v = meVal();
  for (let a = 0; a < n; a++) for (let b = 0; b < n; b++) paintCell(S.slamMap, i - o + a, j - o + b, v);
}
function meLine(c0, c1) {                // Bresenham von Zelle zu Zelle
  let [x0, y0] = c0; const [x1, y1] = c1;
  const dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  let err = dx + dy;
  for (;;) {
    meDab(x0, y0);
    if (x0 === x1 && y0 === y1) break;
    const e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}
function meSnap(a, b, free) {            // Umschalt: Linie auf 0/45/90° einrasten
  if (free) return b;
  const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy);
  const ang = Math.round(Math.atan2(dy, dx) / (Math.PI / 4)) * (Math.PI / 4);
  return [a[0] + L * Math.cos(ang), a[1] + L * Math.sin(ang)];
}
function mePush() {
  const h = S.mapEdit.hist; h.push(S.slamMap.raw.slice()); if (h.length > 50) h.shift();
  S.mapEdit.dirty = true;
}
function meUndo() {
  const h = S.mapEdit && S.mapEdit.hist; if (!h || !h.length) return;
  const old = h.pop(), m = S.slamMap;
  for (let k = 0; k < old.length; k++) if (old[k] !== m.raw[k]) paintCell(m, k % m.dimension_x, Math.floor(k / m.dimension_x), old[k]);
  redraw();
}
function meDown(e, w) {
  if (!S.mapEdit || e.button !== 0) return false;
  mePush();
  if (meTool() === 'line') S.meStroke = { a: w, b: w };
  else { const c = meCell(w); meDab(...c); S.meStroke = { last: c }; }
  redraw(); return true;
}
function meMove(e, w) {
  const st = S.meStroke; if (!st) return;
  if (st.a) st.b = meSnap(st.a, w, !e.shiftKey);
  else { const c = meCell(w); meLine(st.last, c); st.last = c; }
  redraw();
}
function meUp() {
  const st = S.meStroke; if (!st) return;
  if (st.a) meLine(meCell(st.a), meCell(st.b));
  S.meStroke = null; redraw();
}
function drawMeStroke() {                // Vorschau der Linie
  const st = S.meStroke; if (!st || !st.a || S.mode !== 'mapedit') return;
  const [x0, y0] = W2S(...st.a), [x1, y1] = W2S(...st.b);
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1);
  ctx.lineWidth = Math.max(1, +$('meSize').value * S.slamMap.resolution * S.view.scale);
  ctx.strokeStyle = meVal() >= 128 ? 'rgba(25,25,25,.7)' : meVal() ? 'rgba(255,120,0,.8)' : 'rgba(200,60,60,.5)';
  ctx.lineCap = 'square'; ctx.stroke(); ctx.lineCap = 'butt';
  const L = Math.hypot(st.b[0] - st.a[0], st.b[1] - st.a[1]);
  ctx.fillStyle = css('--text'); ctx.font = '12px system-ui'; ctx.fillText(`${L.toFixed(2)} m`, x1 + 8, y1 - 8);
}
function meDimInfo() {
  const m = S.slamMap; if (!m) return;
  $('meDim').textContent = `Karte ${m.dimension_x} × ${m.dimension_y} Zellen = ${(m.dimension_x * m.resolution).toFixed(1)} × `
    + `${(m.dimension_y * m.resolution).toFixed(1)} m, von (${m.real_x.toFixed(2)}, ${m.real_y.toFixed(2)})`;
}
async function meOpen() {                // bearbeitet wird immer die aktuelle Karte im Slamkit
  if (S.mapEdit && S.mapEdit.dirty && !confirm('Ungespeicherte Kartenänderungen verwerfen?')) return;
  S.mapEdit = null;
  S.slamMap = buildMapImage(await api('GET', '/api/slamkit/map'), true);
  S.mapEdit = { hist: [], dirty: false };
  $('mapShow').checked = true; $('mapEditBox').hidden = false; meSizeInfo(); meDimInfo();
  setMode('mapedit');
  toast('Aktuelle Slamkit-Karte wird bearbeitet. „Speichern“ schreibt sie ins Slamkit.', false, 5000);
}
function meClose(force) {
  if (!S.mapEdit) return true;
  if (!force && S.mapEdit.dirty && !confirm('Ungespeicherte Kartenänderungen verwerfen?')) return false;
  S.mapEdit = null; S.meStroke = null; $('mapEditBox').hidden = true;
  if (S.mode === 'mapedit') setMode('view');
  loadSlamMap(true);
  return true;
}
async function meSave() {
  const m = S.slamMap;
  if (S.mapping && !confirm('Das Slamkit kartiert gerade – es kann deine Änderungen beim Weiterfahren überschreiben. Trotzdem speichern?')) return;
  let bin = ''; for (let k = 0; k < m.raw.length; k += 0x8000) bin += String.fromCharCode.apply(null, m.raw.subarray(k, k + 0x8000));
  const r = await api('POST', '/api/slamkit/map/live', {
    dimension_x: m.dimension_x, dimension_y: m.dimension_y, real_x: m.real_x, real_y: m.real_y,
    resolution: m.resolution, cells: btoa(bin) });
  S.mapEdit.dirty = false;
  refreshMapList();
  toast(`Ins Slamkit geschrieben und als Startkarte „${r.map}“ gesichert`);
}
$('btnMapEdit').onclick = () => busy($('btnMapEdit'), meOpen);
// ── Flächen ↔ virtuelle Wände/Spuren im Slamkit ─────────────────────────────
async function linesPull(source) {
  const r = await api('POST', '/api/slamkit/lines/pull', { project: S.project, source: source || null });
  const p = r.report, gone = [...p.areas_removed, ...p.transits_removed];
  if (gone.length && !confirm(`Diese Elemente gibt es dort nicht mehr und werden entfernt:\n${gone.join(', ')}\n\nÜbernehmen?`)) return;
  snapshot();
  S.project = r.project; S.sel = null;
  changed(); autoReplan();
  toast(`Übernommen: ${p.areas_kept + p.areas_new} Flächen (${p.areas_new} neu, ${p.holes} Sperrzonen), `
    + `${p.transits_kept + p.transits_new} Wege (${p.transits_new} neu)` + (p.settings ? ', Einstellungen und Zeitplan' : '') + (r.warnings.length ? ' · ' + r.warnings.join(' · ') : '')
    + ' – Strg+Z macht es rückgängig', !!r.warnings.length, 8000);
}
$('btnLinesPull').onclick = () => busy($('btnLinesPull'), () => linesPull(null));
$('btnLinesPush').onclick = () => busy($('btnLinesPush'), async () => {
  const P = S.project;
  if (!P.dock_in_map && !confirm('Station ist nicht eingemessen – Kartenursprung (0, 0) als Station annehmen?')) return;
  const r = await api('POST', '/api/slamkit/lines/push', { project: P });
  toast(`Ins Slamkit geschrieben: ${r.walls} Wandstücke, ${r.tracks} Spurstücke, ${r.pois} POIs (Namen, Einstellungen, Zeitplan)`
    + ` · ${r.log.join(' · ')} · gesichert als Startkarte „${r.map}“`, false, 8000);
  refreshMapList(); loadSlamMap(true);
});
$('btnStcm').onclick = () => $('stcmFile').click();
$('stcmFile').addEventListener('change', () => busy($('btnStcm'), async () => {
  const f = $('stcmFile').files[0]; $('stcmFile').value = '';
  if (!f) return;
  const buf = new Uint8Array(await f.arrayBuffer());
  let bin = ''; for (let k = 0; k < buf.length; k += 0x8000) bin += String.fromCharCode.apply(null, buf.subarray(k, k + 0x8000));
  const name = f.name.replace(/\.stcm$/i, '').replace(/[^\w\- äöüÄÖÜß.]/g, ' ').trim() || 'Studio-Karte';
  if ([...$('mapList').options].some(o => o.value === name) && !confirm(`Karte „${name}“ gibt es schon. Überschreiben?`)) return;
  const r = await api('POST', '/api/stcm/import', { name, filename: f.name, data: btoa(bin) });
  await refreshMapList(); $('mapList').value = name;
  toast(`STCM übernommen: „${name}“ ${r.size_m[0]} × ${r.size_m[1]} m, ${r.docks} Ladestation(en), ${r.walls} Wand-, ${r.tracks} Spurstücke, ${r.pois} POIs`
    + (r.warnings.length ? ' · ' + r.warnings.join(' · ') : '') + '. Flächen daraus: „Flächen ← gewählte Karte“.', !!r.warnings.length, 9000);
}));

$('btnMapping').onclick = () => busy($('btnMapping'), async () => {
  const on = !S.mapping;
  if (on && !confirm('Kartieren starten?\n\nDie vorhandene Karte bleibt und wächst, während der Roboter fährt. Danach '
    + '„Kartieren beenden“ – die Karte wird dann als Startkarte gesichert.')) return;
  const r = await api('POST', '/api/slamkit/mapping', { on });
  toast(on ? 'Kartieren läuft – Karte als Hintergrund wird alle 5 s aktualisiert' : `Kartieren beendet, gesichert als „${r.map}“`, false, 6000);
  if (on && !$('mapShow').checked) { $('mapShow').checked = true; store.set('mapShow', '1'); }
  await refreshMapList(); loadSlamMap(true);
});
setInterval(() => { if (S.mapping && $('mapShow').checked) loadSlamMap(true); }, 5000);

$('btnMapClear').onclick = () => busy($('btnMapClear'), async () => {
  if (!confirm('Karte im Slamkit LÖSCHEN und neu kartieren?\n\nDie aktuelle Karte im Slamkit geht verloren (gesicherte Karten im '
    + 'Planer bleiben). Danach den Roboter die Fläche abfahren lassen und die neue Karte mit „Karte sichern“ speichern.')) return;
  await api('POST', '/api/slamkit/map/clear');
  toast('Karte gelöscht – das Slamkit kartiert neu. Danach „Karte sichern“.', false, 6000);
  refreshMapList(); loadSlamMap(true);
});
$('btnMeUndo').onclick = meUndo;
$('btnMeSave').onclick = () => busy($('btnMeSave'), meSave);
$('btnMeClose').onclick = () => meClose();
window.addEventListener('beforeunload', e => { if (S.mapEdit && S.mapEdit.dirty) e.preventDefault(); });

try { $('mapShow').checked = store.get('mapShow', '') === '1'; } catch { /* egal */ }
refreshMapList();
if ($('mapShow').checked) loadSlamMap(true);
setInterval(() => { if ($('mapShow').checked) loadSlamMap(true); }, 15000);

// ── Slamkit: Roboterposition ────────────────────────────────────────────────
/** Slamware-Kartenkoordinaten → Planer (Station = Ursprung, Achsen parallel zur Karte). */
function mapToPlan(p) {
  const d = S.project.dock_in_map;
  return d ? [p.x - d.x, p.y - d.y] : [p.x, p.y];
}
function drawRobot() {
  const sk = S.sk;
  if (!sk || !sk.online || !sk.pose) return;
  const [x, y] = mapToPlan(sk.pose), [sx, sy] = W2S(x, y);
  const r = Math.min(40, Math.max(5, 0.12 * S.view.scale)), calibrated = !!S.project.dock_in_map;
  ctx.save(); ctx.translate(sx, sy); ctx.rotate(-sk.pose.yaw);
  ctx.beginPath(); ctx.moveTo(r * 1.5, 0); ctx.lineTo(-r, r); ctx.lineTo(-r * 0.5, 0); ctx.lineTo(-r, -r); ctx.closePath();
  ctx.fillStyle = calibrated ? '#1565c0' : 'rgba(21,101,192,.35)'; ctx.fill();
  ctx.lineWidth = 1.5; ctx.strokeStyle = '#fff'; if (!calibrated) ctx.setLineDash([3, 3]); ctx.stroke();
  ctx.restore(); ctx.setLineDash([]);
  ctx.fillStyle = '#1565c0'; ctx.font = '600 11px system-ui';
  ctx.fillText(calibrated ? 'Roboter' : 'Roboter (Station nicht eingemessen)', sx + r + 6, sy - r);
}
// ── Hinderniserkennung: Lidar-Punkte, Fahrschlauch vorn/hinten, STOPP-Anzeige ─────
S.scan = null;
const OBST_COL = f => f <= 0 ? '#d0352b' : f < 1 ? '#e08a00' : '#2f9a4f';
function drawObstacles() {
  const sc = S.scan, sk = S.sk;
  if (!$('obstShow').checked) return;
  if (!sc || !sk || !sk.online || !sc.pose || sc.pose.x == null) return;
  const [rx, ry] = mapToPlan(sc.pose), yaw = sc.pose.yaw, c = Math.cos(yaw), s = Math.sin(yaw);
  const W = (x, y) => W2S(rx + c * x - s * y, ry + s * x + c * y);   // Roboterrahmen → Bildschirm
  // Fahrschläuche: vorn ab Front, hinten ab Heck, jeweils bis zur Bremsgrenze; Linie = Stoppgrenze
  const P = sc.params, half = P.width / 2;
  for (const [key, sg, off] of [['front', 1, P.front], ['rear', -1, P.rear]]) {
    const st = sc[key], act = sc.active && (sc.active.dir === 'vor') === (sg > 0);
    const col = sc.enabled === false ? '#9a9a9a' : OBST_COL(act ? sc.active.factor : st.factor);   // grau = aus (Station)
    const box = [[off, -half], [off + P.slow, -half], [off + P.slow, half], [off, half]].map(([x, y]) => W(sg * x, y));
    ctx.beginPath(); box.forEach(([x, y], i) => i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)); ctx.closePath();
    ctx.globalAlpha = act ? 0.28 : 0.12; ctx.fillStyle = col; ctx.fill(); ctx.globalAlpha = 1;
    ctx.lineWidth = act ? 2.5 : 1; ctx.strokeStyle = col; ctx.setLineDash(act ? [] : [4, 3]); ctx.stroke(); ctx.setLineDash([]);
    const [a1, a2] = [W(sg * (off + P.stop), -half), W(sg * (off + P.stop), half)];
    ctx.beginPath(); ctx.moveTo(...a1); ctx.lineTo(...a2); ctx.lineWidth = 2; ctx.strokeStyle = '#d0352b'; ctx.stroke();
  }
  ctx.fillStyle = 'rgba(208,53,43,.85)';                                   // Lidar-Punkte
  for (const [x, y] of sc.points) { const [px, py] = W(x, y); ctx.fillRect(px - 1.5, py - 1.5, 3, 3); }
}
function obstText(label, o) {
  if (!o) return '';
  if (o.factor <= 0) return `${label} STOPP ${o.free ?? 0} m`;
  return o.free == null ? `${label} frei` : `${label} ${o.factor < 1 ? 'bremst' : 'frei'} ${o.free} m`;
}
async function pollScan() {
  const el = $('obstStatus');
  if (!$('obstShow').checked || !S.sk || !S.sk.online) { S.scan = null; el.hidden = true; return; }
  try { S.scan = await api('GET', '/api/slamkit/scan'); } catch { S.scan = null; el.hidden = true; return; }
  const sc = S.scan, a = sc.active;
  const fr = a && a.dir === 'vor' ? a : sc.front, re = a && a.dir === 'rück' ? a : sc.rear;
  el.hidden = false;
  if (!sc.enabled) {
    el.className = 'sk off';
    el.textContent = `Hinderniserkennung aus (Station, ${sc.dock_dist} m)`;
    redraw(); return;
  }
  el.textContent = (a ? (a.dir === 'vor' ? '▲ ' : '▼ ') : '') + `${obstText('Vorn', fr)} · ${obstText('Hinten', re)}`;
  const worst = a ? a.factor : Math.min(sc.front.factor, sc.rear.factor);
  el.className = 'sk ' + (a ? (a.factor <= 0 ? 'stop' : a.factor < 1 ? 'weak' : 'on') : (worst <= 0 ? 'weak' : 'on'));
  redraw();
}
setInterval(pollScan, 500);
try { $('obstShow').checked = store.get('obstShow', '') === '1'; } catch { /* egal */ }
$('obstShow').addEventListener('change', () => { store.set('obstShow', $('obstShow').checked ? '1' : ''); pollScan(); redraw(); });

async function pollSlamkit() {
  try { S.sk = await api('GET', '/api/slamkit'); } catch { S.sk = null; }
  const el = $('skStatus'), sk = S.sk;
  if (sk && sk.online) {
    const q = sk.quality;
    el.className = 'sk ' + (q != null && q < 50 ? 'weak' : 'on');
    el.textContent = `Slamkit an · Lokalisierung ${q ?? '–'} %`;
    el.title = `${sk.host} · Position x ${sk.pose.x.toFixed(2)} y ${sk.pose.y.toFixed(2)} m (Slamware-Karte)`
      + (q != null && q < 50 ? ' · Lokalisierung unsicher' : '');
  } else if (sk?.lidar && sk.lidar.state !== 'wach') {
    el.className = 'sk weak';
    el.textContent = { 'schläft': 'Slamkit schläft (Station)', 'aufwachen': 'Slamkit wacht auf …', 'schlafen_gehen': 'Slamkit schläft ein …' }[sk.lidar.state] || 'Slamkit ' + sk.lidar.state;
    el.title = 'Lidar geschont – wacht auf, sobald gefahren werden soll oder der Roboter die Station verlässt';
  } else {
    el.className = 'sk off'; el.textContent = 'Slamkit aus';
    el.title = sk ? `${sk.host} nicht erreichbar: ${sk.error || ''}` : 'Server nicht erreichbar';
  }
  $('btnDockHere').disabled = !(sk && sk.online && sk.pose);
  const d = S.project.dock_in_map;
  $('dockMapInfo').textContent = d ? `eingemessen: x ${(+d.x).toFixed(2)}, y ${(+d.y).toFixed(2)} (Karte)` : 'noch nicht eingemessen';
  redraw();
}
setInterval(pollSlamkit, 500);
$('btnDockHere').onclick = () => {
  const p = S.sk?.pose; if (!p) return;
  if (S.project.dock_in_map && !confirm('Station neu einmessen? Flächen und Wege bleiben relativ zur Station, '
    + 'ihre Lage auf der Slamware-Karte ändert sich dadurch.')) return;
  snapshot();
  S.project.dock_in_map = { x: +p.x.toFixed(3), y: +p.y.toFixed(3), yaw: +p.yaw.toFixed(4) };
  changed(); pollSlamkit();
  toast('Station eingemessen: Roboterposition ist jetzt der Ursprung.');
};

$('btnDockHome').onclick = () => busy($('btnDockHome'), async () => {
  const docks = await api('GET', '/api/slamkit/homedocks');
  if (!docks.length) return toast('Im Slamkit ist keine Ladestation (HomeDock) eingetragen', true);
  const p = docks[0].pose;
  if (S.project.dock_in_map && !confirm(`Station auf den HomeDock (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) setzen? Flächen und Wege `
    + 'bleiben relativ zur Station, ihre Lage auf der Slamware-Karte ändert sich dadurch.')) return;
  snapshot();
  S.project.dock_in_map = { x: +p.x.toFixed(3), y: +p.y.toFixed(3), yaw: +(p.yaw || 0).toFixed(4) };
  changed(); pollSlamkit();
  toast('Station = HomeDock aus dem Slamkit' + (docks.length > 1 ? ` (erste von ${docks.length})` : ''));
});

// ── Neue Programmversion erkennen ───────────────────────────────────────────
let codeVersion = null;
async function checkVersion() {
  try {
    const v = (await api('GET', '/api/version')).version;
    if (codeVersion === null) codeVersion = v;
    else if (v !== codeVersion) $('updBanner').hidden = false;
  } catch { /* Server kurz weg (Neustart) */ }
}
$('btnReload').onclick = () => {
  if (S.dirty) store.set('draft', JSON.stringify({ name: S.name, project: S.project, t: Date.now() }));
  S.dirty = false;                      // Entwurf ist gesichert → keine "Seite verlassen?"-Frage
  location.reload();
};
setInterval(checkVersion, 10000);

// ── Start ───────────────────────────────────────────────────────────────────
window.addEventListener('resize', resize);
new ResizeObserver(resize).observe($('cvWrap'));   // auch Layoutänderungen ohne Fenster-Resize
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', redraw);
(async function init() {
  resize(); setMode('view'); checkVersion();
  try { S.defaults = await api('GET', '/api/defaults'); } catch { /* Server fehlt → Fehler beim ersten Aufruf */ }
  buildVariantButtons();
  await refreshProjectList();
  // Hat der Benutzer in der Zwischenzeit schon etwas geladen/gezeichnet, nichts überschreiben
  const untouched = () => !S.dirty && !S.project.areas.length && !S.project.transits.length;
  try {                                                     // ungespeicherten Entwurf wiederherstellen
    const d = JSON.parse(store.get('draft', '') || 'null');
    if (d && d.project && untouched()) {
      loadInto(d.project, d.name || '');
      S.dirty = true; $('dirty').hidden = false;
      toast('Ungespeicherte Änderungen wiederhergestellt – bitte speichern.', false, 6000);
      return;
    }
  } catch { /* kaputter Entwurf */ }
  const last = store.get('last', '');
  if (last) {
    try {
      const p = await api('GET', '/api/projects/' + encodeURIComponent(last));
      if (untouched()) loadInto(p, last);
      return;
    } catch { /* gelöscht */ }
  }
  if (untouched()) loadInto(emptyProject(), '');
  refreshSide();
})();
