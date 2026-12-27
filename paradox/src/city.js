import { makeRng, hash2, clamp } from './util.js';
import { LEVELS } from './levels.js';
import { TRAFFIC } from './cars.js';
// Город 2 × 2 км: сетка 16 × 16 улиц с шагом 125 м. Описание кварталов чистое и детерминированное,
// им пользуются и физика (коллайдеры, высота земли), и графика (меши).
export const G = 125, N = 16, HALF = 1000, RW = 7;           // RW: половина ширины проезжей части
export const line = i => -937.5 + G * i;
export const cellOf = v => clamp(Math.floor((v + 937.5) / G), -1, N - 1);
export const RIVER = 10, HW = 11, TUN = { j: 5, i0: 2, i1: 5 }, BRIDGES = [1, 4, 7, 13];
export const HWY = { z0: line(1), z1: line(13), h: 8 };
const MERGED = [[12, 0, 14, 2], [2, 8, 3, 8]];               // полигон и двойной квартал четвёртого уровня
const PARKING = new Set(['6,6', '9,8', '3,3', '13,6']);
export const SURF = [
  { name: 'асфальт', mu: 1.0, roll: 0.012 }, { name: 'мокрый асфальт', mu: 0.62, roll: 0.014 }, { name: 'песок', mu: 0.55, roll: 0.1 },
  { name: 'трава', mu: 0.58, roll: 0.055 }, { name: 'плитка', mu: 0.9, roll: 0.015 }, { name: 'металл', mu: 0.8, roll: 0.012 }, { name: 'вода', mu: 0.1, roll: 0.4 },
];
export const A = 0, WET = 1, SAND = 2, GRASS = 3, PAVE = 4, METAL = 5, WATER = 6;

// ---------- дорожный граф
export const nodes = [], edges = [], adj = [];
const inMerged = (bi, bj) => MERGED.find(m => bi >= m[0] && bi <= m[2] && bj >= m[1] && bj <= m[3]);
// есть ли дорога на отрезке: h(i,j) вдоль X от узла i к i+1, v(i,j) вдоль Z от j к j+1
export function roadH(i, j) { if (i < 0 || j < 0 || i >= N - 1 || j >= N) return false; const a = inMerged(i, j - 1); return !(a && a === inMerged(i, j)); }
export function roadV(i, j) { if (i < 0 || j < 0 || i >= N || j >= N - 1) return false; const a = inMerged(i - 1, j); return !(a && a === inMerged(i, j)) && (j !== RIVER || BRIDGES.includes(i) || i === HW); }
(() => {
  for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { nodes.push({ i, j, x: line(i), z: line(j), deg: 0, sig: false, off: 0 }); adj.push([]); }
  const id = (i, j) => i + j * N;
  const add = (a, b, axis, kind, v) => { const e = { id: edges.length, a, b, axis, kind, v, len: Math.abs(axis ? nodes[b].z - nodes[a].z : nodes[b].x - nodes[a].x) }; edges.push(e); adj[a].push({ e: e.id, to: b, d: 1 }); adj[b].push({ e: e.id, to: a, d: -1 }); };
  for (let j = 0; j < N; j++) for (let i = 0; i < N - 1; i++) {
    if (!roadH(i, j)) continue;
    if (j === TUN.j && i >= TUN.i0 && i < TUN.i1) { if (i === TUN.i0) add(id(i, j), id(TUN.i1, j), 0, 2, 17); continue; }
    if (i === HW && j >= 2 && j <= 12) continue;             // под эстакадой улица идёт сквозь, без перекрёстка
    if (i === HW - 1 && j >= 2 && j <= 12) { add(id(i, j), id(i + 2, j), 0, 0, 14); continue; }
    add(id(i, j), id(i + 1, j), 0, 0, 14);
  }
  for (let i = 0; i < N; i++) for (let j = 0; j < N - 1; j++) {
    if (i === HW && j >= 1 && j < 13) { if (j === 1) add(id(i, 1), id(i, 13), 1, 1, 27); continue; }
    if (roadV(i, j)) add(id(i, j), id(i, j + 1), 1, 0, 14);
  }
  nodes.forEach((n, k) => { n.deg = adj[k].length; const ax = new Set(adj[k].map(a => edges[a.e].axis)); n.sig = n.deg >= 3 && ax.size === 2; n.off = ((hash2(n.i, n.j, 5) >>> 0) % 24) * 60; });
})();
// Сигнал светофора зависит только от номера тика, поэтому при повторе петли он всегда тот же. 0 зелёный, 1 жёлтый, 2 красный
export function signal(n, axis, tick) { if (!n.sig) return 0; const t = (((tick + n.off) % 1440) + 1440) % 1440 / 60, u = axis ? t : (t + 12) % 24; return u < 9.5 ? 0 : u < 11.5 ? 1 : 2; }
export function edgeY(e, s) { // высота полотна вдоль ребра от узла a
  if (e.kind === 0) return 0;
  const q = Math.min(s, e.len - s);
  return e.kind === 1 ? HWY.h * clamp((q - 14) / 100, 0, 1) : -6.3 * clamp((q - 14) / 70, 0, 1);
}

// A* по узлам, blk: занятые авариями рёбра. Возвращает длину пути, путь в out (узлы, включая начало)
const gS = new Float64Array(N * N), fS = new Float64Array(N * N), from = new Int16Array(N * N), st = new Uint8Array(N * N), heap = new Int16Array(4096);
export function astar(a, b, banEdge, blk, out, max) {
  gS.fill(1e9); st.fill(0); from.fill(-1); let hn = 0;
  const push = n => { let i = hn++; while (i > 0) { const p = (i - 1) >> 1; if (fS[heap[p]] <= fS[n]) break; heap[i] = heap[p]; i = p; } heap[i] = n; };
  const pop = () => { const r = heap[0], n = heap[--hn]; let i = 0; for (;;) { let c = 2 * i + 1; if (c >= hn) break; if (c + 1 < hn && fS[heap[c + 1]] < fS[heap[c]]) c++; if (fS[heap[c]] >= fS[n]) break; heap[i] = heap[c]; i = c; } heap[i] = n; return r; };
  const h = n => (Math.abs(nodes[n].x - nodes[b].x) + Math.abs(nodes[n].z - nodes[b].z)) / 27;
  gS[a] = 0; fS[a] = h(a); push(a);
  while (hn) {
    const n = pop(); if (n === b) break; if (st[n]) continue; st[n] = 1;
    for (const q of adj[n]) {
      if (st[q.to] || (n === a && q.e === banEdge)) continue;
      const e = edges[q.e], g = gS[n] + e.len / e.v + (nodes[q.to].sig ? 4 : 0) + (blk && blk[q.e] ? 90 : 0);
      if (g < gS[q.to] && hn < 4090) { gS[q.to] = g; from[q.to] = n; fS[q.to] = g + h(q.to); push(q.to); }
    }
  }
  if (from[b] < 0) return 0;
  let c = 0; for (let n = b; n >= 0; n = from[n]) c++;
  let k = c - 1; for (let n = b; n >= 0; n = from[n], k--) if (k < max) out[k] = n;
  return Math.min(c, max);
}
export const edgeBetween = (a, b) => adj[a].find(q => q.to === b);

// ---------- кварталы
export function district(bi, bj) {
  if (bj === RIVER) return 'river';
  if (bi < 0 || bj < 0 || bi >= N - 1 || bj >= N - 1) return bj >= N - 1 ? 'sea' : 'edge';
  if (bi >= 12 && bj <= 2) return 'proving';
  if (PARKING.has(bi + ',' + bj)) return 'parking';
  if (bj >= 13) return 'port';
  const r = (hash2(bi, bj, 7) >>> 0) / 4294967296;
  if (inMerged(bi, bj)) return 'industry';
  if (bj >= 11 || (bi >= 12 && bj <= 9)) return r < 0.14 ? 'site' : 'industry';
  if (r < 0.09) return 'park';
  if (r < 0.18) return 'site';
  return bi >= 5 && bi <= 10 && bj >= 4 ? 'center' : 'homes';
}

// Слои массива текстур (см. render/textures.js)
export const T = { plain: 0, asphalt: 1, pave: 2, grass: 3, sand: 4, concrete: 5, panel: 6, brick: 7, glass: 8, metal: 9, shop: 10, container: 11, roof: 12, doors: 13, hazard: 14, mesh: 15 };

export class City {
  constructor() { this.cache = new Map(); this.arena = 0; }
  setArena(id) { this.arena = id; this.cache.clear(); }
  chunk(ci, cj) {
    const k = ci * 100 + cj; let c = this.cache.get(k);
    if (!c) { if (this.cache.size > 90) { const f = this.cache.keys().next().value; this.cache.delete(f); } c = buildLayout(ci, cj, this.arena); this.cache.set(k, c); if (c.main) { const m = this.chunk(...c.main); c.areas = m.areas; c.cuts = m.cuts; } }
    return c;
  }
  at(x, z) { return this.chunk(cellOf(x), cellOf(z)); }
  // коллайдеры вокруг точки, без выделения памяти после разогрева
  gather(x, z, r, out) {
    out.boxes.length = out.decks.length = out.chunks.length = out.mains.length = 0;
    const i0 = cellOf(x - r), i1 = cellOf(x + r), j0 = cellOf(z - r), j1 = cellOf(z + r);
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
      const q = this.chunk(i, j); out.chunks.push(q);
      const c = q.main ? this.chunk(...q.main) : q; if (q.main && out.mains.includes(c)) continue; out.mains.push(c);
      for (const b of c.boxes) if (Math.abs(b.x - x) < b.r + r && Math.abs(b.z - z) < b.r + r) out.boxes.push(b);
      for (const d of c.decks) if (Math.abs(d.x - x) < d.hx + r && Math.abs(d.z - z) < d.hz + r) out.decks.push(d);
    }
    return out;
  }
}
export const makeNear = () => ({ boxes: [], decks: [], chunks: [], mains: [], dyn: null });

// Высшая опора под точкой не выше yMax. Результат в GR, чтобы не создавать объекты
export const GR = { y: 0, nx: 0, ny: 1, nz: 0, s: 0 };
export function ground(x, z, yMax, near) {
  let y = -60, s = WATER, nx = 0, nz = 0, ny = 1, c = null;
  const ci = cellOf(x), cj = cellOf(z);
  for (const q of near.chunks) if (q.ci === ci && q.cj === cj) { c = q; break; }
  if (c) {
    const b = baseAt(c, x, z);
    if (b <= yMax || b === -6) { y = b; s = baseAt.s; }
  }
  for (const d of near.decks) {
    const dx = x - d.x, dz = z - d.z; if (dx > d.hx || dx < -d.hx || dz > d.hz || dz < -d.hz) continue;
    const t = d.axis ? (dz / d.hz + 1) / 2 : (dx / d.hx + 1) / 2, h = d.y0 + (d.y1 - d.y0) * t;
    if (h > y && h <= yMax) { y = h; s = d.s; const g = (d.y1 - d.y0) / (2 * (d.axis ? d.hz : d.hx)), q = 1 / Math.sqrt(1 + g * g); nx = d.axis ? 0 : -g * q; nz = d.axis ? -g * q : 0; ny = q; }
  }
  if (near.dyn) for (const d of near.dyn) {
    if (!d.on) continue; const dx = x - d.x, dz = z - d.z; if (dx > d.hx || dx < -d.hx || dz > d.hz || dz < -d.hz) continue;
    if (d.y > y && d.y <= yMax) { y = d.y; s = METAL; nx = nz = 0; ny = 1; }
  }
  for (const b of near.boxes) {
    if (b.y1 <= y || b.y1 > yMax) continue; const dx = x - b.x, dz = z - b.z, u = dx * b.c - dz * b.s, w = dx * b.s + dz * b.c;
    if (u < b.hx && u > -b.hx && w < b.hz && w > -b.hz) { y = b.y1; s = PAVE; nx = nz = 0; ny = 1; }
  }
  GR.y = y; GR.s = s; GR.nx = nx; GR.ny = ny; GR.nz = nz; return y;
}
function baseAt(c, x, z) {
  baseAt.s = A;
  for (const q of c.cuts) if (x > q[0] && x < q[1] && z > q[2] && z < q[3]) { baseAt.s = WATER; return q[4]; }
  const lx = x - c.x0, lz = z - c.z0, w = c.rw && lx < RW, e = c.re && G - lx < RW, n = c.rn && lz < RW, so = c.rs && G - lz < RW;
  if (w || e || n || so) return 0;
  baseAt.s = c.surf;
  for (const a of c.areas) if (x > a[0] && x < a[1] && z > a[2] && z < a[3]) baseAt.s = a[4];
  return 0.15;
}

function buildLayout(ci, cj, arena) {
  const x0 = line(ci), z0 = line(cj), type = district(ci, cj), R = makeRng(hash2(ci, cj, 45));
  const c = { ci, cj, x0, z0, type, surf: PAVE, boxes: [], decks: [], cuts: [], areas: [], vis: [], cyl: [], trees: [], lamps: [], heads: [], props: [], parked: [],
    rn: roadH(ci, cj), rs: roadH(ci, cj + 1), rw: roadV(ci, cj), re: roadV(ci + 1, cj) };
  const xa = Math.max(-HALF, x0), xb = Math.min(HALF, x0 + G), za = Math.max(-HALF, z0), zb = Math.min(HALF, z0 + G);
  Object.assign(c, { xa: ci < 0 ? -HALF : xa, xb, za: cj < 0 ? -HALF : za, zb });
  // бокс: коллайдер и/или видимая деталь. lod 0 виден всегда, 1 только вблизи
  const box = (x, z, w, d, y0, y1, o = {}) => {
    const rot = o.rot || 0, b = { x, z, hx: w / 2, hz: d / 2, c: Math.cos(rot), s: Math.sin(rot), y0, y1, r: Math.hypot(w, d) / 2 };
    if (o.solid !== false) c.boxes.push(b);
    if (o.m !== undefined) c.vis.push({ x, z, w, d, y0, y1, rot, m: o.m, t: o.t ?? 0xffffff, top: o.top ?? T.roof, tt: o.tt ?? 0x8c8c8c, lod: o.lod || 0, u: o.u || 0, rough: o.rough ?? 0.85, met: o.met ?? 0, em: o.em ?? 0 });
    return b;
  };
  const cyl = (x, z, r, y0, y1, o = {}) => { if (o.solid !== false) c.boxes.push({ x, z, hx: r * 0.85, hz: r * 0.85, c: 1, s: 0, y0, y1, r: r * 1.2 }); c.cyl.push({ x, z, r, r2: o.r2 ?? r, y0, y1, n: o.n || 12, m: o.m ?? T.concrete, t: o.t ?? 0xbdbdbd, lod: o.lod || 0, rough: o.rough ?? 0.7, met: o.met ?? 0, em: o.em ?? 0 }); };
  const deck = (xa, xb, za, zb, y0, y1, axis, s, o = {}) => c.decks.push({ x: (xa + xb) / 2, z: (za + zb) / 2, hx: (xb - xa) / 2, hz: (zb - za) / 2, y0, y1, axis, s, th: o.th ?? 0.5, m: o.m ?? T.concrete, t: o.t ?? 0x9a9a98, mark: o.mark || 0, vis: o.vis !== false });
  const tree = (x, z, s = 1) => { c.trees.push([x, z, s * (0.8 + R() * 0.5), R() * 6.3]); c.boxes.push({ x, z, hx: 0.22, hz: 0.22, c: 1, s: 0, y0: 0, y1: 4, r: 0.35 }); };
  const pick = a => a[(R() * a.length) | 0];
  const cx = x0 + G / 2, cz = z0 + G / 2, P = 52.5;           // центр квартала и половина застройки
  const lv = LEVELS.find(l => l.id === arena && l.cells.some(q => q[0] === ci && q[1] === cj));

  streets(c, box, R);
  if (lv) { c.surf = A; c.arena = lv.id; if (lv.cells[0][0] === ci && lv.cells[0][1] === cj) arenaLayout(lv, box, deck, c); else c.main = lv.cells[0]; }
  else if (type === 'homes') homes(); else if (type === 'center') center(); else if (type === 'industry') industry(); else if (type === 'port') port();
  else if (type === 'parking') parking(); else if (type === 'site') site(); else if (type === 'park') park(); else if (type === 'proving') proving(); else if (type === 'edge') edge();
  if (type === 'river') river(); if (type === 'sea') sea();
  tunnel(); highway();
  c.props.forEach((q, k) => { const ty = (hash2(k, ci, cj) >>> 0) % 3, p = TRAFFIC[ty], b = { x: q[1], z: q[2], hx: p.hw, hz: p.hl, c: Math.cos(q[3]), s: Math.sin(q[3]), y0: q[4] ?? 0.15, y1: (q[4] ?? 0.15) + p.body.H, r: 2.5, pk: (ci + 1) * 10000 + (cj + 1) * 100 + k + 1, type: ty, yaw: q[3], hue: ((hash2(k, cj, ci) >>> 0) % 100) / 100 }; c.boxes.push(b); c.parked.push(b); });
  return c;

  function shops(x, z, w, d, side) { // витрины первого этажа вдоль улицы
    const o = { solid: false, m: T.shop, t: 0xffffff, top: T.plain, tt: 0x2b2d30, em: 1 };
    if (side < 2) box(x, z + (side ? 1 : -1) * (d / 2 + 0.25), w * 0.96, 0.5, 0.15, 4.1, o); else box(x + (side === 3 ? 1 : -1) * (w / 2 + 0.25), z, 0.5, d * 0.96, 0.15, 4.1, o);
  }
  function roofStuff(x, z, w, d, y) { for (let k = 0; k < 3; k++) box(x + (R() - 0.5) * w * 0.6, z + (R() - 0.5) * d * 0.6, 1.5 + R() * 3, 1.5 + R() * 2, y, y + 1 + R() * 2, { solid: false, m: T.metal, t: 0x9aa0a4, lod: 1 }); }
  function homes() {
    c.surf = PAVE; c.areas.push([cx - 34, cx + 34, cz - 34, cz + 34, GRASS]);
    const tint = pick([0xd8d2c4, 0xcfd6d8, 0xe0c9b0, 0xc9cbbd, 0xd9d9d9]), m = pick([T.panel, T.panel, T.brick]), n = 3 + (R() * 2 | 0);
    for (let s = 0; s < 4; s++) {
      if (s >= n) { for (let k = 0; k < 4; k++) { const q = -36 + k * 24; s === 3 ? tree(cx + 44, cz + q) : tree(cx + q, cz + 44); } continue; }
      const H = 3 * (4 + (R() * R() * 14 | 0)) + 1.2, len = 62 + R() * 18, th = 13;
      const [x, z, w, d] = s === 0 ? [cx, cz - P + th / 2 + 3, len, th] : s === 1 ? [cx, cz + P - th / 2 - 3, len, th] : s === 2 ? [cx - P + th / 2 + 3, cz, th, len * 0.72] : [cx + P - th / 2 - 3, cz, th, len * 0.72];
      box(x, z, w, d, 0.1, H, { m, t: tint, u: R() * 9 | 0 }); roofStuff(x, z, w, d, H);
      if (R() < 0.55) shops(x, z, w, d, s);
    }
    for (let k = 0; k < 7; k++) tree(cx + (R() - 0.5) * 60, cz + (R() - 0.5) * 60);
    for (let k = 0; k < 6; k++) c.props.push(['car', cx - 30 + k * 12, cz + (R() < 0.5 ? 1 : -1) * 31, R() < 0.5 ? 1.57 : -1.57]);
  }
  function center() {
    const q = R() < 0.35 ? 1 : 2;
    for (let i = 0; i < q; i++) for (let j = 0; j < q; j++) {
      const w = (q === 1 ? 70 : 44) - R() * 8, d = (q === 1 ? 70 : 44) - R() * 8, x = q === 1 ? cx : cx + (i ? 1 : -1) * 26, z = q === 1 ? cz : cz + (j ? 1 : -1) * 26;
      const m = pick([T.glass, T.glass, T.brick, T.panel]), t = m === T.glass ? pick([0x9fb4bf, 0x8c98a3, 0xb7b2a6, 0x7f949c]) : pick([0xcdbfae, 0xb98f78, 0xd8d8d4]), H = 20 + R() * R() * (q === 1 ? 105 : 70), pod = 6 + (R() * 2 | 0) * 3;
      box(x, z, w, d, 0.1, pod, { m: T.concrete, t: 0x8f8f8d });
      for (let s = 0; s < 4; s++) shops(x, z, w, d, s);
      box(x, z, w * 0.82, d * 0.82, pod, H, { m, t, u: R() * 9 | 0, rough: m === T.glass ? 0.25 : 0.85, met: m === T.glass ? 0.5 : 0 }); roofStuff(x, z, w * 0.8, d * 0.8, H);
      if (H > 60) cyl(x, z, 0.4, H, H + 18, { solid: false, m: T.metal, n: 6, em: 0 });
    }
    for (let k = 0; k < 4; k++) { tree(cx - 50, cz - 38 + k * 25, 0.8); tree(cx + 50, cz - 38 + k * 25, 0.8); }
  }
  function industry() {
    c.surf = A; const m = inMerged(ci, cj) ? 1 : 0, w = 62, d = 40 + R() * 16, H = 10 + R() * 6, x = cx - 14, z = cz - 18 + R() * 8, t = pick([0xa9b0b3, 0x8fa0a6, 0xb5a58f, 0x9b8f86]);
    box(x, z, w, d, 0.1, H, { m: T.metal, t, top: T.metal, tt: 0x7d8386 });
    for (let k = 0; k < 6; k++) box(x - w / 2 + 6 + k * (w / 6), z, 4, d * 0.96, H, H + 2.6, { solid: false, m: T.glass, t: 0x93a0a4, tt: 0x6d7376 }); // зубчатая кровля
    box(x, z + d / 2 + 0.2, w * 0.7, 0.4, 0.15, 5, { solid: false, m: T.doors, t: 0xffffff, top: T.plain, em: 0.4 });
    for (let k = 0; k < 2 + R() * 2; k++) { const h = 28 + R() * 22, X = cx + 28 + k * 9, Z = cz - 34 + R() * 12; cyl(X, Z, 2.1, 0, h, { r2: 1.4, t: 0xb79a88, m: T.brick }); cyl(X, Z, 1.65, h, h + 1.6, { solid: false, t: 0xd9512a, m: T.plain }); }
    for (let k = 0; k < 3; k++) cyl(cx + 30 + (k % 2) * 14, cz + 2 + k * 14, 5.6, 0, 8 + R() * 5, { n: 20, m: T.metal, t: 0xd2d5d6, met: 0.3 });
    box(cx + 10, cz + 22, 0.9, 46, 5.2, 6.1, { m: T.metal, t: 0xc8883f, top: T.metal, solid: false, lod: 1 }); for (let k = 0; k < 4; k++) box(cx + 10, cz + 2 + k * 13, 0.5, 0.5, 0, 5.2, { m: T.metal, t: 0x6e7478 });
    for (let k = 0; k < 5; k++) box(cx - 42 + k * 7.5, cz + 40, 2.5, 6.1, 0.15, 2.75, { m: T.container, t: pick([0xb5482a, 0x2f6184, 0x6d7a43, 0x9c9c9c]), top: T.container });
    if (!m) fence();
  }
  function fence() { for (const [x, z, w, d] of [[cx - 30, cz - P + 1, 44, 0.3], [cx + 30, cz - P + 1, 44, 0.3], [cx - P + 1, cz - 30, 0.3, 44], [cx - P + 1, cz + 30, 0.3, 44], [cx + P - 1, cz - 30, 0.3, 44], [cx + P - 1, cz + 30, 0.3, 44], [cx - 30, cz + P - 1, 44, 0.3], [cx + 30, cz + P - 1, 44, 0.3]]) { box(x, z, w, d, 0.1, 2.3, { m: T.concrete, t: 0xa7a7a3, lod: 1 }); } }
  function port() {
    c.surf = A; const col = [0xb5482a, 0x2f6184, 0x3f7a5b, 0xc9a13a, 0x8b9094, 0x7c3f4d];
    for (let i = 0; i < 6; i++) for (let j = 0; j < 3; j++) { const h = R() * 4.4 | 0; for (let k = 0; k < h; k++) box(cx - 42 + i * 13 + (i > 2 ? 8 : 0), cz - 34 + j * 24, 12, 7.6, 0.15 + k * 2.6, 0.15 + (k + 1) * 2.6, { m: T.container, t: pick(col), top: T.container, tt: pick(col), solid: k === 0 }); if (h > 1) c.boxes[c.boxes.length - 1].y1 = 0.15 + h * 2.6; }
    if (cj === 14) crane(cx, cz + 36);
    if (R() < 0.6) box(cx + 45, cz, 11, 60, 0.1, 9, { m: T.metal, t: 0x9fb0b5, top: T.metal });
  }
  function crane(x, z) { const o = { m: T.plain, t: 0xe0702a, top: T.plain, tt: 0xe0702a }; for (const sx of [-9, 9]) for (const sz of [-8, 8]) box(x + sx, z + sz, 1.2, 1.2, 0, 26, o); box(x, z - 8, 19.2, 1.2, 24, 26, { ...o, solid: false }); box(x, z + 8, 19.2, 1.2, 24, 26, { ...o, solid: false }); for (const s of [-4, 4]) box(x + s, z + 12, 1.1, 62, 26, 27.6, { ...o, solid: false }); box(x, z + 18, 5, 4, 23.6, 26, { solid: false, m: T.glass, t: 0x444a50 }); }
  function parking() { // четыре уровня, настилы и рампы проезжаемые
    c.surf = A; const lv = 3.3, X0 = cx - 38, X1 = cx + 38, Z0 = cz - 24, Zm = cz + 13, Z1 = cz + 21;
    for (let k = 1; k <= 4; k++) {
      const y = 0.15 + k * lv; deck(X0, X1, Z0, Zm, y, y, 0, PAVE, { th: 0.35 }); deck(X0, cx - 20, Zm, Z1, y, y, 0, PAVE, { th: 0.35 }); deck(cx + 20, X1, Zm, Z1, y, y, 0, PAVE, { th: 0.35 });
      deck(cx - 20, cx + 20, Zm, Z1, y - lv, y, 0, PAVE, { th: 0.35, m: T.asphalt });
      for (const [x, z, w, d] of [[cx, Z0, 76, 0.4], [X0, cz - 1.5, 0.4, 45], [X1, cz - 1.5, 0.4, 45], [cx - 29, Z1, 18, 0.4], [cx + 29, Z1, 18, 0.4]]) box(x, z, w, d, y - 0.35, y + 1, { m: T.concrete, t: 0xd6d6d2, top: T.concrete });
      box(cx, Z1, 40, 0.35, y - lv, y + 0.9, { m: T.concrete, t: 0xc8c8c4, top: T.concrete, lod: 1 });
    }
    for (let i = 0; i < 5; i++) for (const z of [Z0 + 1, cz - 5.5, Zm - 0.6]) box(X0 + 1 + i * 18.5, z, 0.6, 0.6, 0, 0.15 + 4 * lv, { m: T.concrete, t: 0xb9b9b5 });
    box(X0 - 3, cz - 16, 5, 9, 0, 17, { m: T.glass, t: 0x8896a0 }); for (let k = 0; k < 8; k++) c.props.push(['car', X0 + 8 + k * 8.4, Z0 + 5, k % 3 ? 0 : 3.14, 0.15 + (1 + k % 3) * lv]);
    for (let k = 0; k < 6; k++) tree(cx - 40 + k * 16, cz + 42);
  }
  function site() {
    c.surf = SAND; const f = 3 + (R() * 5 | 0), w = 34, d = 24, x = cx - 12, z = cz - 12;
    for (let k = 1; k <= f; k++) box(x, z, w, d, k * 3.4 - 0.3, k * 3.4, { solid: false, m: T.concrete, t: 0xb4b2ac, top: T.concrete, tt: 0xaaa79f });
    for (let i = 0; i < 4; i++) for (let j = 0; j < 3; j++) box(x - 16 + i * 10.6, z - 11 + j * 11, 0.7, 0.7, 0, f * 3.4 + 1.4, { m: T.concrete, t: 0xa9a7a1 });
    const o = { m: T.plain, t: 0xf0a02a, top: T.plain, tt: 0xf0a02a }, H = 44; box(cx + 26, cz + 14, 1.8, 1.8, 0, H, o); const a = R() * 6.28; box(cx + 26 + Math.sin(a) * 12, cz + 14 + Math.cos(a) * 12, 1.3, 46, H, H + 1.4, { ...o, rot: a, solid: false }); box(cx + 26 - Math.sin(a) * 11, cz + 14 - Math.cos(a) * 11, 3, 4, H - 1.6, H, { solid: false, m: T.concrete });
    for (let k = 0; k < 3; k++) box(cx + 34, cz - 40 + k * 5, 6, 2.5, 0.15, 2.7, { m: T.container, t: 0xd9dcdd, top: T.metal });
    for (let k = 0; k < 6; k++) box(cx - 38 + k * 6, cz + 34, 3, 1.4, 0.15, 1.1, { m: T.brick, t: 0xc77a55, top: T.brick, tt: 0xc77a55 });
    for (let k = 0; k < 8; k++) { box(cx - 44 + k * 12.5, cz + P - 1, 8, 0.2, 0.1, 2, { m: T.hazard, t: 0xffffff, top: T.plain, lod: 1 }); }
  }
  function park() { c.surf = GRASS; c.areas.push([cx - 3, cx + 3, cz - P, cz + P, PAVE], [cx - P, cx + P, cz - 3, cz + 3, PAVE]); for (let k = 0; k < 34; k++) { const x = cx + (R() - 0.5) * 98, z = cz + (R() - 0.5) * 98; if (Math.abs(x - cx) > 6 && Math.abs(z - cz) > 6) tree(x, z, 1.15); } cyl(cx, cz, 5, 0, 0.7, { n: 24, t: 0xc7c7c3 }); cyl(cx, cz, 0.9, 0.7, 3.2, { n: 12, t: 0xd8d8d4, solid: false }); }
  function proving() { // полигон: общий участок 3 × 3 квартала, всё строит клетка (13,1)
    c.surf = A; if (ci !== 13 || cj !== 1) { c.main = [13, 1]; return; }
    box(cx, cz - 165, 60, 4, 0, 5, { m: T.hazard, t: 0xffffff, top: T.concrete }); // стена
    box(cx + 60, cz - 150, 8, 3, 0, 2.4, { m: T.hazard, top: T.concrete }); cyl(cx + 85, cz - 140, 0.6, 0, 6, { t: 0xe5e5e5, m: T.concrete }); // смещённый барьер и столб
    deck(cx - 86, cx - 78, cz - 60, cz - 40, 2.6, 0.15, 1, METAL, { m: T.metal, t: 0xe0702a }); deck(cx - 86, cx - 78, cz - 100, cz - 80, 0.15, 2.6, 1, METAL, { m: T.metal, t: 0xe0702a }); // трамплин и приёмник
    for (const [k, s] of [[0, WET], [1, SAND], [2, GRASS]]) c.areas.push([cx - 170, cx - 100, cz - 60 + k * 50, cz - 20 + k * 50, s]);
    for (let k = 0; k < 12; k++) c.boxes.push({ x: cx + 100 + (k % 3) * 22, z: cz - 20 + (k / 3 | 0) * 26, hx: 1.2, hz: 4, c: 1, s: 0, y0: 0, y1: 2.6, r: 4.3 }), c.vis.push({ x: cx + 100 + (k % 3) * 22, z: cz - 20 + (k / 3 | 0) * 26, w: 2.4, d: 8, y0: 0.15, y1: 2.6, rot: 0, m: T.container, t: k % 2 ? 0x8b9094 : 0xb5482a, top: T.container, tt: 0x8b9094, lod: 0, u: 0, rough: 0.8, met: 0, em: 0 });
    box(cx - 40, cz + 160, 70, 14, 0, 7, { m: T.glass, t: 0x9aa7ad });
  }
  function edge() {
    c.surf = GRASS; const w = c.xb - c.xa, d = c.zb - c.za;
    for (let k = 0; k < 14; k++) { const x = c.xa + R() * w, z = c.za + R() * d; if (Math.abs(x) > 952 || Math.abs(z) > 952) tree(x, z, 1.5); }
    if (ci < 0) box(-HALF + 1, (c.za + c.zb) / 2, 2, d, 0, 5, { m: T.concrete, t: 0x9d9d99 }); if (ci === N - 1) box(HALF - 1, (c.za + c.zb) / 2, 2, d, 0, 5, { m: T.concrete, t: 0x9d9d99 });
    if (cj < 0) box((c.xa + c.xb) / 2, -HALF + 1, w, 2, 0, 5, { m: T.concrete, t: 0x9d9d99 });
  }
  function river() {
    const a = z0 + 12, b = z0 + G - 12, br = [ci, ci + 1].filter(i => i >= 0 && i < N && BRIDGES.includes(i));
    c.cuts.push([c.xa - 1, c.xb + 1, a, b, -6]); c.water = [c.xa, c.xb, a, b];
    if (ci < 0) box(-HALF + 1, cz, 2, G, -6, 5, { m: T.concrete, t: 0x9d9d99 }); if (ci === N - 1) box(HALF - 1, cz, 2, G, -6, 5, { m: T.concrete, t: 0x9d9d99 });
    for (const i of br) { const X = line(i), lo = Math.max(c.xa, X - 10), hi = Math.min(c.xb, X + 10); deck(lo, hi, a, b, 0, 0, 1, A, { th: 1.1, m: T.asphalt, t: 0xffffff, mark: 1 }); const sx = i === ci ? 1 : -1; box(X + sx * 9.4, cz, 0.5, b - a, 0, 1.1, { m: T.concrete, t: 0xd0d0cc, top: T.concrete }); arch(X + sx * 9.9, a, b); }
    const spans = []; let p = c.xa; for (const i of [ci, ci + 1]) { if (!br.includes(i) && i !== HW) continue; const X = line(i); if (i === ci) p = X + 10; else spans.push([p, X - 10]); } if (!spans.length) spans.push([p, c.xb]);
    for (const [l, h] of spans) for (const z of [a - 0.4, b + 0.4]) box((l + h) / 2, z, h - l, 0.5, -6, 1.0, { m: T.concrete, t: 0xb9b9b5, top: T.concrete });
  }
  function arch(x, a, b) { const n = 10, L = b - a; for (let k = 0; k < n; k++) { const h = t => 12 * Math.sin(Math.PI * t), z = a + L * (k + 0.5) / n; const y = h((k + 0.5) / n); box(x, z, 0.8, L / n + 0.4, y, y + 1.3, { solid: false, m: T.plain, t: 0xd8dadb, top: T.plain, tt: 0xd8dadb }); if (k % 2) box(x, z, 0.18, 0.18, 0, y, { solid: false, m: T.plain, t: 0xd8dadb, lod: 1 }); } }
  function sea() {
    const a = line(N - 1) + 30; c.surf = A; c.cuts.push([c.xa - 1, c.xb + 1, a, HALF + 5, -6]); c.water = [c.xa, c.xb, a, HALF];
    box((c.xa + c.xb) / 2, a - 0.4, c.xb - c.xa, 0.8, -4, 0.7, { m: T.hazard, t: 0xffffff, top: T.concrete });
    if (ci === 3 || ci === 8) { const X = cx, t = pick([0x27343d, 0x7b2f22]); box(X, a + 15, 96, 15, -3, 5, { m: T.plain, t, top: T.metal, solid: false }); for (let k = 0; k < 7; k++) box(X - 40 + k * 10.4, a + 15, 9, 12, 5, 7.6 + (R() * 3 | 0) * 2.6, { solid: false, m: T.container, t: pick([0xb5482a, 0x2f6184, 0x3f7a5b, 0xc9a13a]), top: T.container }); box(X + 40, a + 15, 9, 13, 5, 19, { solid: false, m: T.panel, t: 0xe6e6e2 }); }
  }
  function tunnel() {
    if (cj !== TUN.j && cj !== TUN.j - 1) return; if (ci < TUN.i0 || ci >= TUN.i1) return;
    const Z = line(TUN.j), S = line(TUN.i0), E = line(TUN.i1), cl = v => clamp(v, x0, x0 + G), z1 = cj === TUN.j ? Z : Z - 7.4, z2 = cj === TUN.j ? Z + 7.4 : Z;
    const put = (a, b, y0, y1, o) => { a = Math.max(a, x0); b = Math.min(b, x0 + G); if (b > a) o(a, b); }, sg = cj === TUN.j ? 1 : -1;
    c.cuts.push([Math.max(S + 14, x0 - 1), Math.min(E - 14, x0 + G + 1), z1 - (cj === TUN.j ? 1 : 0), z2 + (cj === TUN.j ? 0 : 1), -30]);
    const h = x => -6.3 * clamp((Math.min(x - S, E - x) - 14) / 70, 0, 1);
    for (const [a, b] of [[S + 14, S + 84], [S + 84, E - 84], [E - 84, E - 14]]) put(a, b, 0, 0, (p, q) => deck(p, q, z1, z2, h(p), h(q), 0, A, { m: T.asphalt, t: 0xffffff, th: 0.3, mark: 2 }));
    put(S + 80, E - 80, 0, 0, (p, q) => { deck(p, q, z1, z2, 0.15, 0.15, 0, PAVE, { th: 0.9, m: T.pave, t: 0xffffff }); });
    put(S + 14, E - 14, 0, 0, (p, q) => { const open = (a, b) => { a = Math.max(a, p); b = Math.min(b, q); if (b > a) box((a + b) / 2, Z + sg * 7.9, b - a, 1, -7, 1.1, { m: T.concrete, t: 0xc4c4c0, top: T.concrete }); }; open(S + 14, S + 80); open(E - 80, E - 14); const a = Math.max(S + 80, p), b = Math.min(E - 80, q); if (b > a) box((a + b) / 2, Z + sg * 7.9, b - a, 1, -7, 0.1, { m: T.concrete, t: 0xc4c4c0, top: T.concrete }); });
    if (cj === TUN.j) for (const X of [S + 79.5, E - 79.5]) if (X > x0 && X <= x0 + G) c.vis.push({ x: X, z: Z, w: 1, d: 16, y0: -0.9, y1: 1.1, rot: 0, m: T.hazard, t: 0xffffff, top: T.concrete, tt: 0xaaaaaa, lod: 0, u: 0, rough: 0.8, met: 0, em: 0 });
    c.tun = [Math.max(S + 80, x0), Math.min(E - 80, x0 + G), sg];
  }
  function highway() {
    if (ci !== HW && ci !== HW - 1) return; if (cj < 1 || cj > 12) return;
    const X = line(HW), x1 = ci === HW ? X : X - 7.6, x2 = ci === HW ? X + 7.6 : X, sg = ci === HW ? 1 : -1, H = HWY.h;
    const h = z => H * clamp((Math.min(z - HWY.z0, HWY.z1 - z) - 14) / 100, 0, 1);
    const cut = [z0, HWY.z0 + 14, HWY.z0 + 114, HWY.z1 - 114, HWY.z1 - 14, z0 + G].filter(v => v >= z0 && v <= z0 + G).sort((a, b) => a - b);
    for (let k = 0; k + 1 < cut.length; k++) { const a = cut[k], b = cut[k + 1]; if (b - a < 0.1 || (h(a) === 0 && h(b) === 0)) continue; deck(x1, x2, a, b, h(a), h(b), 1, A, { th: 0.9, m: T.asphalt, t: 0xffffff, mark: 1 });
      const n = h(a) === h(b) ? 1 : 10; for (let i = 0; i < n; i++) { const p = a + (b - a) * i / n, q = a + (b - a) * (i + 1) / n, y = Math.min(h(p), h(q)); box(X + sg * 7.4, (p + q) / 2, 0.5, q - p, y - 0.9, Math.max(h(p), h(q)) + 0.95, { m: T.concrete, t: 0xcfcfcb, top: T.concrete }); } }
    if (ci === HW) for (let k = 0; k < 5; k++) { const z = z0 + 12.5 + k * 25, y = h(z) - 0.9; if (Math.abs(z - z0) < 12 || Math.abs(z - z0 - G) < 12 || y < 1.2) continue; box(X, z, 2.2, 1.6, cj === RIVER ? -6 : 0, y, { m: T.concrete, t: 0xb4b4b0 }); box(X, z, 13, 1.8, y - 0.9, y, { solid: false, m: T.concrete, t: 0xb4b4b0 }); }
  }
}
function streets(c, box, R) { // фонари и светофоры по улицам, которыми владеет клетка (северная и западная)
  const lamp = (x, z, a) => { c.lamps.push([x, z, a]); c.boxes.push({ x, z, hx: 0.16, hz: 0.16, c: 1, s: 0, y0: 0, y1: 8, r: 0.25 }); };
  if (c.rn && !(c.cj === TUN.j && c.ci >= TUN.i0 && c.ci < TUN.i1)) for (let k = 0; k < 3; k++) { lamp(c.x0 + 25 + k * 37, c.z0 + 8.2, Math.PI); if (k < 2) lamp(c.x0 + 43 + k * 37, c.z0 - 8.2, 0); }
  if (c.rw && !(c.ci === HW && c.cj >= 1 && c.cj < 13) && c.cj !== RIVER) for (let k = 0; k < 3; k++) { lamp(c.x0 + 8.2, c.z0 + 25 + k * 37, -Math.PI / 2); if (k < 2) lamp(c.x0 - 8.2, c.z0 + 43 + k * 37, Math.PI / 2); }
  if (c.ci >= 0 && c.cj >= 0 && c.ci < N && c.cj < N) {
    const id = c.ci + c.cj * N, n = nodes[id]; if (!n.sig) return;
    for (const q of adj[id]) { // стойка справа перед стоп-линией для каждого въезда
      const e = edges[q.e], fx = e.axis ? 0 : -q.d, fz = e.axis ? -q.d : 0, x = n.x - fx * 9.5 - fz * 8.6, z = n.z - fz * 9.5 + fx * 8.6;
      c.heads.push([x, z, Math.atan2(fx, fz), id, e.axis]); c.boxes.push({ x, z, hx: 0.14, hz: 0.14, c: 1, s: 0, y0: 0, y1: 5, r: 0.2 });
    }
  }
}
function arenaLayout(lv, box, deck, c) {
  { const [ox, oz] = lv.origin, [hx, hz] = lv.half; for (let x = -hx + 8; x <= hx - 7; x += 17.4) for (const s of [-1, 1]) c.lamps.push([ox + x, oz + s * (hz + 1.4), s < 0 ? 0 : Math.PI]); for (let z = -hz + 14; z < hz - 10; z += 19) for (const s of [-1, 1]) c.lamps.push([ox + s * (hx + 1.4), oz + z, -s * Math.PI / 2]); } // фонари стоят за стенами арены и на езду не влияют
  const [ox, oz] = lv.origin;
  for (const w of lv.walls) box(ox + w[0], oz + w[1], w[2], w[3], w[4] ?? 0, w[5] ?? 4, { m: w[6] ?? T.concrete, t: w[7] ?? 0xb7b9ba, top: T.concrete, tt: 0x777b7e });
  for (const d of lv.decks || []) deck(ox + d[0], ox + d[1], oz + d[2], oz + d[3], d[4], d[5], d[6], METAL, { th: 0.5, m: T.metal, t: 0xb9bec2 });
  for (const q of lv.pits || []) { c.cuts.push([ox + q[0], ox + q[1], oz + q[2], oz + q[3], -6]); (c.pits ||= []).push([ox + q[0], ox + q[1], oz + q[2], oz + q[3]]); }
  for (const a of lv.areas || []) c.areas.push([ox + a[0], ox + a[1], oz + a[2], oz + a[3], a[4]]);
}
