// trackset.js - training track sets and the one function that turns a track description into walls.
// A set is a list of small track descriptions (kept in this browser as rt.trainSet):
//   {kind: 'maze', width_mm, seed}            straight 4 m maze corridor: wall errors + side openings
//   {kind: 'shape', preset, width_mm, seed}   a built-in shape (curves, corners, loops)
//   {kind: 'mine', id}                         one of "My tracks" (drawn on the site, shared with the Playground)
import { EndlessCorridor, mergeEnv, buildTrack, TRACK_PRESETS, isLoopPreset } from './corridor.js';
import { TRAIN_ERRORS, robotWidthMm } from './train-core.js';
import { myTracks } from './tracklib.js';

export const MAZE_LEN = 4.0;   // m
export const GENERAL_SHAPES = ['straight', 's_bend', 'corner_left', 'corner_right', 'zigzag', 'u_turn', 'loop_oval'];
const round5 = (x) => Math.round(x / 5) * 5;

/** maze runner widths: robot width + 40 mm (20 mm each side: less and the robot's corners touch the walls at
 *  any start angle) up to 3x robot width, n steps (closer together at the narrow end) */
export function mazeWidths(robot, n = 6) {
  const w = robotWidthMm(robot), lo = w + 40, hi = Math.max(lo + 10, 3 * w);
  return Array.from({ length: n }, (_, i) => round5(lo * Math.pow(hi / lo, i / Math.max(1, n - 1))));
}
/** the general set's width: comfortable room on both sides */
export const generalWidth = (robot) => round5(1.6 * robotWidthMm(robot));

export function defaultSet(base, robot) {
  if (base === 'general') return GENERAL_SHAPES.map((preset, i) => ({ kind: 'shape', preset, width_mm: generalWidth(robot), seed: 31 * (i + 1) }));
  return mazeWidths(robot).map((width_mm, i) => ({ kind: 'maze', width_mm, seed: 101 * (i + 1) }));
}

/** wall errors of a hand-built maze for this width: they never close the corridor in on the robot.
 *  Openings as wide as the corridor, maze cell = corridor width + 120 mm. */
export function errorsFor(width_mm, robot) {
  const e = JSON.parse(JSON.stringify(TRAIN_ERRORS));
  const room = Math.max(0, (width_mm - robotWidthMm(robot)) / 2);
  e.jitter.mm = Math.min(e.jitter.mm, 0.2 * room);
  e.tilt.max_mm = Math.min(20, 0.25 * room);
  e.bumps.mm = Math.min(e.bumps.mm, 0.2 * room);
  e.steps.mm = Math.min(e.steps.mm, 0.15 * room);
  for (const k of ['jitter', 'bumps', 'steps']) if (e[k].mm < 0.5) e[k].on = false;
  e.openings.cell_mm = width_mm + 120;
  return e;
}

function lookupMine(id) { const m = myTracks().find((x) => x.id === id); return m || null; }
export function trackName(d, t) {
  if (d.kind === 'maze') return t('ts.maze_name', { w: d.width_mm });
  if (d.kind === 'shape') return `${t('track.' + d.preset)} · ${d.width_mm} mm`;
  const m = lookupMine(d.id); return m ? m.name : t('ts.missing');
}

function bounds(walls) {
  let a = Infinity, b = Infinity, c = -Infinity, d = -Infinity;
  for (let i = 0; i < walls.length; i += 2) { a = Math.min(a, walls[i]); c = Math.max(c, walls[i]); b = Math.min(b, walls[i + 1]); d = Math.max(d, walls[i + 1]); }
  return [a, b, c, d];
}
/** a finish line `back` m before the end of path P (loops: one lap, just before the start seam) */
function finishBefore(P, back, hw) {
  let left = back;
  for (let i = P.length - 1; i > 0; i--) {
    const [x1, y1] = P[i - 1], [x2, y2] = P[i], L = Math.hypot(x2 - x1, y2 - y1);
    if (L >= left || i === 1) {
      const f = Math.max(0, (L - left) / (L || 1)), fx = x1 + (x2 - x1) * f, fy = y1 + (y2 - y1) * f, a = Math.atan2(y2 - y1, x2 - x1);
      return [fx - Math.sin(a) * hw, fy + Math.cos(a) * hw, fx + Math.sin(a) * hw, fy - Math.cos(a) * hw];
    }
    left -= L;
  }
  return null;
}

/** track description -> {walls, center, spawn, finish, length, width, room, closed, bounds} (flat arrays, metres), or null */
export function compileTrack(d, robot) {
  const rw = robotWidthMm(robot);
  if (d.kind === 'maze') {
    const e = mergeEnv({ mode: 'endless', width_mm: d.width_mm, seed: d.seed });
    e.errors = errorsFor(d.width_mm, robot);
    const c = new EndlessCorridor(e); c.ensure(MAZE_LEN + 1);
    const L = MAZE_LEN, hw = c.halfWidthAt(L - 0.2);
    const walls = c.wallsFlat(-0.5, L + 0.3);
    return { walls, center: c.centerFlat(-0.5, L + 0.3), spawn: [0.3, 0, 0], finish: [L - 0.2, hw + 0.05, L - 0.2, -hw - 0.05],
      length: L - 0.5, width: d.width_mm, room: (d.width_mm - rw) / 2, closed: false, bounds: bounds(walls) };
  }
  let tr;
  if (d.kind === 'mine') { const m = lookupMine(d.id); if (!m) return null; tr = m.track; }
  else tr = { preset: d.preset, width_mm: d.width_mm, radius_mm: 300, closed: isLoopPreset(d.preset) };
  if (tr.imported) {
    const im = tr.imported;
    if (!im.center || !im.center.length || !im.finish) return null;   // no centre line / finish: cannot score progress
    const w = Math.round(2000 * im.center[2]);
    return { walls: im.walls, center: im.center, spawn: im.spawn, finish: im.finish, length: 4, width: w, room: (w - rw) / 2, closed: false, bounds: im.bounds || bounds(im.walls) };
  }
  const pts = tr.points || TRACK_PRESETS[tr.preset] || TRACK_PRESETS.straight, w = tr.width_mm;
  const b = buildTrack(pts, w / 1000, (tr.radius_mm || 300) / 1000, 0.002, d.seed || 1, !!tr.closed);
  const finish = b.finish || finishBefore(b.path, 0.15, w / 2000);
  return { walls: b.walls, center: b.center, spawn: b.spawn, finish, length: b.length, width: w, room: (w - rw) / 2, closed: b.closed, bounds: b.bounds };
}

const KEY = 'rt.trainSet2';   // 2: narrowest maze corridor robot + 40 mm (old sets started at + 20)
export function loadSet(robot) {
  try { const s = JSON.parse(localStorage.getItem(KEY) || 'null'); if (s && Array.isArray(s.items)) return s; } catch (e) { /* ignore */ }
  return { base: 'maze', items: defaultSet('maze', robot) };
}
export function saveSet(s) { try { localStorage.setItem(KEY, JSON.stringify(s)); } catch (e) { /* ignore */ } }

/** where two legs of a drawn track come closer than the corridor width (walls would overlap) */
export function overlaps(b, width_m) {
  const P = b.path, cum = [0];
  for (let i = 1; i < P.length; i++) cum.push(cum[i - 1] + Math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]));
  const total = cum[cum.length - 1];
  for (let i = 0; i < P.length; i += 2) for (let j = i + 2; j < P.length; j += 2) {
    let ds = cum[j] - cum[i]; if (b.closed) ds = Math.min(ds, total - ds);
    if (ds > 2.5 * width_m && Math.hypot(P[i][0] - P[j][0], P[i][1] - P[j][1]) < width_m + 0.03) return true;
  }
  return false;
}

/** draw a compiled track into a canvas (fit to its bounds), robot at its start */
export function drawThumb(cv, tr, robot, dark = false) {
  const g = cv.getContext('2d'), W = cv.width, H = cv.height;
  g.clearRect(0, 0, W, H);
  if (!tr) return;
  const [x0, y0, x1, y1] = tr.bounds, pad = 0.08, s = Math.min(W / (x1 - x0 + 2 * pad), H / (y1 - y0 + 2 * pad));
  const ox = (W - (x1 - x0) * s) / 2, oy = (H - (y1 - y0) * s) / 2, px = (x) => ox + (x - x0) * s, py = (y) => H - oy - (y - y0) * s;
  g.strokeStyle = dark ? '#e6edf3' : '#222'; g.lineWidth = 1.4; g.beginPath();
  const w = tr.walls; for (let k = 0; k < w.length; k += 4) { g.moveTo(px(w[k]), py(w[k + 1])); g.lineTo(px(w[k + 2]), py(w[k + 3])); } g.stroke();
  if (tr.finish) { const f = tr.finish; g.strokeStyle = '#c8352e'; g.lineWidth = 2; g.beginPath(); g.moveTo(px(f[0]), py(f[1])); g.lineTo(px(f[2]), py(f[3])); g.stroke(); }
  const b = robot.body, [sx, sy, h] = tr.spawn, c = Math.cos(h), sn = Math.sin(h);
  const pts = [[b.front_mm, b.width_mm / 2], [b.front_mm, -b.width_mm / 2], [-b.rear_mm, -b.width_mm / 2], [-b.rear_mm, b.width_mm / 2]].map(([u, v]) => [sx + (u * c - v * sn) / 1000, sy + (u * sn + v * c) / 1000]);
  g.fillStyle = '#1b7f5a'; g.beginPath(); pts.forEach(([x, y], i) => (i ? g.lineTo(px(x), py(y)) : g.moveTo(px(x), py(y)))); g.closePath(); g.fill();
}
