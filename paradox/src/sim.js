// Симуляция без графики. Всё изменяемое состояние мира лежит в одном Float64Array S и одном Int16Array SI,
// поэтому снимок мира это копия двух массивов, а перемотка: снимок + точный пересчёт не более 14 тиков по журналу ввода.
import { clamp, lerp, wrapPi, rngNext, makeRng } from './util.js';
import { CARS, TRAFFIC } from './cars.js';
import { City, makeNear, ground, GR, SURF, A, WET, GRASS, nodes, edges, adj, signal, edgeY, astar, edgeBetween, line, cellOf, N } from './city.js';
import { LEVELS } from './levels.js';

import { Soft, MN, MP } from './soft.js';
export const HZ = 60, DT = 1 / HZ, LOOP = 45 * HZ, SNAP = 15, SNAPS = 184, RING = 4096;
export const W = { tick: 0, rng: 1, done: 2, par: 3, parM: 4, sunk: 5, debris: 6, test: 7, size: 10 };
export const C = { p: 0, q: 3, v: 7, w: 10, comp: 13, om: 17, ang: 21, steer: 25, gear: 26, rpm: 27, shift: 28, thr: 29, brk: 30, hb: 31, slip: 32, eng: 36, susp: 37, parts: 41, crush: 42, peak: 47, hitT: 48, hitV: 49, surf: 50, load: 54, vmax: 58, air: 59, cool: 60, temp: 61, gbx: 62, tp: 63, brk2: 67, lost: 69, oil: 70, still: 71, doors: 72, glass: 73, size: 76 };
export const T = { on: 0, type: 1, e: 2, dir: 3, s: 4, d: 5, dT: 6, v: 7, ri: 8, rn: 9, conn: 10, x: 11, y: 12, z: 13, yaw: 14, vx: 15, vz: 16, wy: 17, stuck: 18, crush: 19, key: 23, hue: 24, blink: 25, brake: 26, ang: 27, size: 28 };
export const B = { type: 0, x: 1, y: 2, z: 3, vx: 4, vy: 5, vz: 6, yaw: 7, pitch: 8, roll: 9, wy: 10, wp: 11, wr: 12, sleep: 13, size: 14 };
export const M = { val: 0, on: 1, timer: 2, last: 3, info: 4, inside: 5, size: 6 };
export const NT = 72, NP = 8, NB = 32, NM = 12, ROUTE = 40, CH = 24, MAXGHOST = 4, NKEY = 20, ND = MN * 3;
export const OC = W.size, OT = OC + C.size, OB = OT + (NT + NP) * T.size, OM = OB + NB * B.size, SIZE = OM + NM * M.size;
const BLK = NT * ROUTE, SISIZE = BLK + edges.length;
export const FREE_START = [line(8) - 5.25, line(6) + 40, 0], TEST = { x: 750, z: -750 };
const G0 = 9.81, CLIMB = 0.28, PARTS = ['bumperF', 'bumperR', 'hood', 'trunk', 'doorL', 'doorR', 'mirrorL', 'mirrorR'], BODY = { 1: [0.18, 0.35, 4], 2: [0.32, 0.45, 25], 3: [0.42, 0.42, 14] };
const WHEEL = ['FL', 'FR', 'RL', 'RR'], GLASS = ['windshield', 'glassR', 'glassDL', 'glassDR', 'glassQL', 'glassQR'];
const bodyDim = t => BODY[t] || (t >= 18 ? [0.33, 0.12, 20] : [0.4, 0.08, 14]);

// ---------- пересечение двух прямоугольников на плоскости. Нормаль смотрит от b к a
const HIT = { nx: 0, nz: 0, pen: 0, px: 0, pz: 0 };
function corners(a, b) { // углы a внутри b
  for (let k = 0; k < 4; k++) {
    const u = k & 1 ? a.hx : -a.hx, w = k & 2 ? a.hz : -a.hz, x = a.x + u * a.c + w * a.s, z = a.z - u * a.s + w * a.c, dx = x - b.x, dz = z - b.z;
    if (Math.abs(dx * b.c - dz * b.s) <= b.hx + 1e-6 && Math.abs(dx * b.s + dz * b.c) <= b.hz + 1e-6) { corners.x += x; corners.z += z; corners.n++; }
  }
}
export function sat(a, b) {
  const dx = a.x - b.x, dz = a.z - b.z; let best = 1e9;
  for (let k = 0; k < 4; k++) {
    const o = k < 2 ? a : b, ax = k & 1 ? o.s : o.c, az = k & 1 ? o.c : -o.s;
    const ra = a.hx * Math.abs(a.c * ax - a.s * az) + a.hz * Math.abs(a.s * ax + a.c * az), rb = b.hx * Math.abs(b.c * ax - b.s * az) + b.hz * Math.abs(b.s * ax + b.c * az);
    const d = dx * ax + dz * az, pen = ra + rb - Math.abs(d); if (pen <= 0) return false;
    if (pen < best - 1e-9) { best = pen; const g = d < 0 ? -1 : 1; HIT.nx = ax * g; HIT.nz = az * g; }
  }
  corners.x = corners.z = corners.n = 0; corners(a, b); corners(b, a); HIT.pen = best;
  if (corners.n) { HIT.px = corners.x / corners.n; HIT.pz = corners.z / corners.n; } else { HIT.px = (a.x + b.x) / 2; HIT.pz = (a.z + b.z) / 2; }
  return true;
}
const obb = () => ({ x: 0, z: 0, c: 1, s: 0, hx: 1, hz: 1 });

export class World {
  constructor(mirror) { // mirror: копия мира в основном потоке, считает другой поток
    this.city = new City(); this.S = new Float64Array(SIZE); this.SI = new Int16Array(SISIZE); this.init = new Float64Array(SIZE); this.initI = new Int16Array(SISIZE);
    this.snaps = Array.from({ length: mirror ? 0 : SNAPS }, () => new Float64Array(SIZE)); this.snapsI = Array.from({ length: mirror ? 0 : SNAPS }, () => new Int16Array(SISIZE));
    this.log = new Uint8Array(RING * 4);
    this.pool = Array.from({ length: MAXGHOST + 1 }, () => ({ d: new Float32Array((LOOP + 1) * CH), n: 0, key: new Float32Array(NKEY * ND), kt: new Int32Array(NKEY), nk: 0, car: 0 }));
    this.soft = new Soft(); this.fr = {}; this.disp = new Float32Array(ND); this.wear = this.soft.wear; this.pb = this.soft.pb; this.initB = this.soft.state.slice(); this.snapsB = this.snaps.map(() => new Uint8Array(this.initB.length)); this.bk = new Int32Array(24);
    this.ghosts = []; this.cur = this.pool.pop(); this.near = makeNear(); this.nearB = makeNear(); this.near.dyn = []; this.ev = []; this.mute = false; this.head = 0;
    this.a = obb(); this.b = obb(); this.in = { steer: 0, thr: 0, brk: 0, hb: false, assist: true };
    this.blkTmp = new Uint8Array(edges.length); this.routeTmp = new Int16Array(ROUTE); this.tc = new Float64Array((NT + NP) * 2); this.pv = new Float64Array(3);
  }
  get tick() { return this.S[0]; }
  get speed() { const S = this.S, v = OC + C.v; return Math.hypot(S[v], S[v + 1], S[v + 2]); }
  fwd() { const S = this.S, q = OC + C.q, x = S[q], y = S[q + 1], z = S[q + 2], w = S[q + 3]; return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]; }

  start({ mode, level = 0, car = 0, seed = 7, wet = 0, phys = 2 }) {
    this.mode = mode; this.phys = phys; this.level = mode === 'level' ? LEVELS.find(l => l.id === level) : null; this.car = car; this.spec = CARS[car]; this.wet = this.level ? this.level.wet : wet; this.seed = seed;
    this.city.setArena(this.level ? this.level.id : 0);
    while (this.ghosts.length) this.pool.push(this.ghosts.pop());
    const s = this.spec, wb = s.wf - s.wr;
    this.soft.load(s, phys); this.c0 = [0, 1, 2, 3].map(i => s.mass * G0 * (i < 2 ? -s.wr : s.wf) / wb / 2 / s.k); this.N0 = this.c0.map(c => c * s.k);
    this.mech = this.level ? this.level.mech.map(m => { const [ox, oz] = this.level.origin; const o = { ...m, x: ox + (m.x ?? (m.x0 + m.x1) / 2), z: oz + m.z }; o.box = m.t === 'gate' ? { x: o.x, z: o.z, hx: m.w / 2, hz: m.d / 2, c: 1, s: 0, y0: -1, y1: m.h, r: Math.hypot(m.w, m.d) / 2, gate: 1 } : null; o.y = this.level.plateY?.[m.id] ?? 0; return o; }) : [];
    this.near.dyn = this.mech.filter(m => m.t === 'lift' || m.t === 'bridge').map(m => m.deck = { x: m.x, z: m.z, hx: (m.w || 0) / 2, hz: (m.d || m.w) / 2, y: 0.15, on: 1 });
    this.nearB.dyn = this.near.dyn;
    this.S.fill(0); this.SI.fill(0); this.S[W.rng] = seed * 7919 + (this.level ? this.level.id : 0) * 131;
    const p = this.level ? [this.level.origin[0] + this.level.start[0], this.level.origin[1] + this.level.start[1], this.level.start[2]] : mode === 'crash' ? [TEST.x, TEST.z - 40, Math.PI] : FREE_START;
    this.place(p[0], p[1], p[2]); this.spawnProps(p); if (mode !== 'crash') for (let i = 0; i < NT; i++) this.spawnTraffic(i, true);
    this.syncMech(); this.init.set(this.S); this.initI.set(this.SI); this.initB.set(this.soft.state); this.reset();
  }
  place(x, z, yaw, v = 0) {
    const S = this.S, o = OC; S.fill(0, o, o + C.size); this.city.gather(x, z, 6, this.near); ground(x, z, 3, this.near);
    S[o] = x; S[o + 1] = GR.y + this.spec.cg; S[o + 2] = z; S[o + C.q + 1] = Math.sin(yaw / 2); S[o + C.q + 3] = Math.cos(yaw / 2); S[o + C.gear] = 1; S[o + C.rpm] = this.spec.idle; S[o + C.hitT] = -999; S[o + C.cool] = 1; S[o + C.temp] = 88; S.fill(1, o + C.tp, o + C.tp + 4); S[o + C.brk2] = S[o + C.brk2 + 1] = 1; S[o + C.oil] = 1;
    for (let i = 0; i < 4; i++) { S[o + C.comp + i] = this.c0[i]; S[o + C.load + i] = this.N0[i]; S[o + C.om + i] = v / this.spec.R; }
    S[o + C.v] = Math.sin(yaw) * v; S[o + C.v + 2] = Math.cos(yaw) * v;
    if (v) { let g = 1; while (g < 6 && v / this.spec.R * this.spec.gears[g - 1] * this.spec.final * 9.549 > this.spec.redline * 0.8) g++; S[o + C.gear] = g; }
    this.soft.place(x, S[o + 1], z, yaw, v); this.assess();
  }
  reset() { // новая попытка: то же начальное состояние, копии остаются
    this.S.set(this.init); this.SI.set(this.initI); this.head = 0; this.soft.state.set(this.initB); this.assess(); this.cur.n = 0; this.cur.nk = 0; this.cur.car = this.car; this.cur.phys = this.phys; this.ev.length = 0; this.syncMech(); this.record(); this.snap();
  }
  commit() { // текущая попытка становится копией
    if (this.ghosts.length >= (this.level?.copies ?? 0)) return false;
    const c = this.cur; c.n = Math.min(this.tick, LOOP); while (c.nk && c.kt[c.nk - 1] > c.n) c.nk--;
    this.ghosts.push(c); this.cur = this.pool.pop(); this.reset(); return true;
  }
  dropGhost() { const g = this.ghosts.pop(); if (g) { this.pool.push(g); this.reset(); } return !!g; }
  record() {
    if (this.mode !== 'level') return; const S = this.S, t = this.tick; if (t > LOOP) return; const d = this.cur.d, k = t * CH, o = OC, f = this.fwd();
    for (let i = 0; i < 7; i++) d[k + i] = S[o + i];
    d[k + 7] = S[o + C.v] * f[0] + S[o + C.v + 1] * f[1] + S[o + C.v + 2] * f[2]; d[k + 8] = S[o + C.steer]; for (let i = 0; i < 4; i++) d[k + 9 + i] = S[o + C.comp + i];
    d[k + 13] = S[o + C.ang] % 6283.185307; d[k + 14] = S[o + C.ang + 2] % 6283.185307; d[k + 15] = (S[o + C.brk] > 0.05 ? 1 : 0) | (S[o + C.hb] ? 2 : 0) | (S[o + C.gear] < 0 ? 4 : 0); d[k + 16] = S[o + C.rpm]; d[k + 17] = S[o + C.parts];
    for (let i = 0; i < 4; i++) d[k + 18 + i] = S[o + C.crush + i]; d[k + 22] = S[o + C.eng]; d[k + 23] = Math.max(S[o + C.slip], S[o + C.slip + 1], S[o + C.slip + 2], S[o + C.slip + 3]); this.cur.n = t; if (!this.mute) this.recordShape(t);
  }
  recordShape(t) { // форма кузова для копии: новый кадр, когда хоть один узел ушёл на 3 см
    const c = this.cur, D = this.disp, n = this.soft.n * 3, g = this.soft.nw; while (c.nk && c.kt[c.nk - 1] >= t) c.nk--;
    const a = (c.nk - 1) * ND; let far = 0; for (let i = 0; i < n; i++) if (!g[(i / 3) | 0]) far = Math.max(far, Math.abs(D[i] - (c.nk ? c.key[a + i] : 0))); if (far < 0.03) return;
    const k = Math.min(c.nk, NKEY - 1); c.key.set(D, k * ND); c.kt[k] = t; c.nk = k + 1;
  }
  snap() { if (!this.snaps.length) return; const k = (this.tick / SNAP) % SNAPS; this.snapsB[k].set(this.soft.state); this.snaps[k].set(this.S); this.snapsI[k].set(this.SI); }
  get tail() { return Math.max(0, this.head - LOOP); }
  // ---------- время
  step(inp) {
    const t = this.tick, k = (t % RING) * 4, L = this.log;
    L[k] = Math.round(clamp(inp.steer, -1, 1) * 127) + 128; L[k + 1] = Math.round(clamp(inp.thr, 0, 1) * 255); L[k + 2] = Math.round(clamp(inp.brk, 0, 1) * 255); L[k + 3] = (inp.hb ? 1 : 0) | (inp.assist === false ? 0 : 2);
    this.advance(); this.head = this.S[0]; if (this.head % SNAP === 0) this.snap(); // новое действие стирает всё, что было записано дальше
  }
  seek(t) { // точное восстановление мира на момент t
    t = clamp(Math.round(t), this.tail, this.head); const b = Math.floor(t / SNAP) * SNAP, k = (b / SNAP) % SNAPS;
    this.S.set(this.snaps[k]); this.SI.set(this.snapsI[k]); this.soft.state.set(this.snapsB[k]); this.assess(); this.syncMech(); this.mute = true;
    while (this.S[0] < t) this.advance();
    this.assess(); this.mute = false; this.ev.length = 0; return this.tick;
  }
  emit(type, x, y, z, a, b) { if (!this.mute && this.ev.length < 64) this.ev.push({ type, x, y, z, a, b }); }
  rnd() { this.S[W.rng] = rngNext(this.S[W.rng]); return rngNext.v; }
  advance() {
    const S = this.S, k = (S[0] % RING) * 4, L = this.log, I = this.in, o = OC;
    I.steer = (L[k] - 128) / 127; I.thr = L[k + 1] / 255; I.brk = L[k + 2] / 255; I.hb = !!(L[k + 3] & 1); I.assist = !!(L[k + 3] & 2);
    const vx = S[o + C.v], vy = S[o + C.v + 1], vz = S[o + C.v + 2];
    this.stepMech(); this.city.gather(S[o], S[o + 2], 7, this.near); for (const m of this.mech) if (m.box && m.box.y1 > 0.05) this.near.boxes.push(m.box);
    this.carStep(DT / 2); this.carStep(DT / 2); this.assess();
    this.stepTraffic(); this.stepBodies();
    const g = Math.hypot(S[o + C.v] - vx, S[o + C.v + 1] - vy, S[o + C.v + 2] - vz) / DT / G0; if (g > S[o + C.peak]) S[o + C.peak] = g;
    const sp = this.speed; if (sp > S[o + C.vmax]) S[o + C.vmax] = sp;
    if (S[o + 1] < -3 && this.near.dyn && !(S[W.sunk])) { let deep = false; for (const c of this.near.chunks) for (const q of (c.main ? this.city.chunk(...c.main) : c).cuts) if (q[4] === -6 && S[o] > q[0] && S[o] < q[1] && S[o + 2] > q[2] && S[o + 2] < q[3]) deep = true; if (deep) { S[W.sunk] = 1; this.emit('sunk', S[o], S[o + 1], S[o + 2]); } }
    if (this.level && !S[W.done] && !S[W.par] && !S[W.sunk]) { const [ox, oz] = this.level.origin, [fx, fz] = this.level.finish; if (Math.abs(S[o] - ox - fx) < 4.6 && Math.abs(S[o + 2] - oz - fz) < 4.6) { S[W.done] = S[0] + 1; this.emit('finish'); } }
    S[0]++; this.record();
  }

  // ---------- автомобиль игрока. Мотор и коробка здесь, кузов, подвеска, шины и удары в ядре мягкого тела
  drive(dt) {
    const S = this.S, o = OC, sp = this.spec, I = this.in, s = this.soft, f = this.fr, wh = s.wh, dot = a => S[o + 7] * a[0] + S[o + 8] * a[1] + S[o + 9] * a[2], lonV = dot(f.Z), latV = dot(f.X), wy = S[o + 11];
    // коробка: торможение на месте включает задний ход
    let gear = S[o + C.gear], thr = I.thr, brk = I.brk;
    if (gear > 0 && brk > 0.1 && thr < 0.05 && lonV < 0.8) gear = -1; else if (gear < 0 && thr > 0.05 && lonV > -0.8) gear = 1;
    if (gear < 0) { const t = thr; thr = brk; brk = t; }
    const dead = S[o + C.eng] >= 1; S[o + C.thr] += clamp(thr - S[o + C.thr], -10 * dt, 6 * dt); S[o + C.brk] += clamp(brk - S[o + C.brk], -12 * dt, 9 * dt); S[o + C.hb] = I.hb ? 1 : 0;
    thr = S[o + C.thr]; brk = S[o + C.brk];
    // руль: предел угла зависит от скорости, при скольжении помощник доворачивает по вектору движения
    const vm = Math.max(4, Math.abs(lonV)), lim = Math.min(sp.steer, (sp.wf - sp.wr) * 11 / (vm * vm) + 0.12);
    const beta = lonV > 5 ? Math.atan2(latV + wy * sp.wf, lonV) : 0, tgt = clamp(I.steer * lim + (I.assist ? beta * 0.72 : beta * 0.25), -sp.steer, sp.steer);
    S[o + C.steer] += clamp(tgt - S[o + C.steer], -4.2 * dt, 4.2 * dt); const steer = S[o + C.steer];
    // двигатель и автомат: побитая коробка теряет старшие передачи, при полном отказе тяги нет
    const gx = S[o + C.gbx], top = gx < 0.25 ? 6 : gx < 0.5 ? 3 : 2, box = gx >= 0.85 ? 0 : 1 - gx * 0.45, cut = s.cut;
    const dF = sp.drive[0], dR = sp.drive[1], omD = (dF * (S[o + C.om] + S[o + C.om + 1]) + dR * (S[o + C.om + 2] + S[o + C.om + 3])) / 2;
    const ratio = (gear < 0 ? -sp.rev : sp.gears[gear - 1]) * sp.final, rw = Math.abs(omD * ratio) * 9.549, slipLaunch = sp.idle + thr * sp.redline * 0.42;
    const rpmT = clamp(Math.max(rw, gear === 1 || gear < 0 ? slipLaunch : sp.idle), dead ? 0 : sp.idle, sp.redline * 1.04); S[o + C.rpm] += (rpmT - S[o + C.rpm]) * Math.min(1, dt * 22);
    if (S[o + C.shift] > 0) S[o + C.shift] -= dt;
    else if (gear > 0) {
      const g = lonV / sp.R * sp.gears[gear - 1] * sp.final * 9.549, up = sp.redline * lerp(0.5, 0.94, thr);
      if (gear < top && g > up) { gear++; S[o + C.shift] = 0.16; this.emit('shift', 0, 0, 0, 1); }
      else if (gear > 1 && lonV / sp.R * sp.gears[gear - 2] * sp.final * 9.549 < sp.redline * lerp(0.34, 0.68, thr)) { gear--; S[o + C.shift] = 0.1; }
    }
    if (gear > top) gear = top; S[o + C.gear] = gear;
    const u = S[o + C.rpm] / sp.redline, hot = clamp((S[o + C.temp] - 112) / 30, 0, 0.75), curve = u > 1 ? 0 : clamp(1.02 - 1.5 * (u - 0.62) * (u - 0.62), 0.3, 1), health = dead ? 0 : (1 - 0.7 * S[o + C.eng]) * (1 - hot);
    let Te = sp.torque * curve * thr * health; if (thr < 0.05 && rw > sp.idle * 1.3) Te = -sp.torque * 0.16 * u; if (S[o + C.shift] > 0) Te *= 0.1;
    const esc = I.assist && !I.hb && lonV > 5 ? clamp((Math.abs(Math.atan2(latV, lonV)) - 0.18) / 0.22, 0, 1) : 0, Tw = Te * ratio * 0.9 * box * (1 - 0.9 * esc); // стабилизация: при сносе кормы меньше тяги и подтормаживание внешнего переднего колеса
    for (let i = 0; i < 4; i++) {
      const w = i * 24, front = i < 2, tp = S[o + C.tp + i], line = S[o + C.brk2 + (i === 0 || i === 3 ? 0 : 1)], share = (front ? dF : dR) / 2, lost = S[o + C.parts] & (256 << i), su = SURF[S[o + C.surf + i]], loose = S[o + C.surf + i] === GRASS || S[o + C.surf + i] === 2;
      let mu = su.mu; if (S[o + C.surf + i] === GRASS) mu = lerp(mu, 0.42, this.wet); else if (S[o + C.surf + i] === A || S[o + C.surf + i] === 4) mu = lerp(mu, SURF[WET].mu, this.wet);
      wh[w] = sp.R * (0.9 + 0.1 * tp); wh[w + 1] = 2.4e5 * (0.45 + 0.55 * tp); wh[w + 3] = lost || cut[i] ? 0 : Tw * share; wh[w + 4] = lost ? 0 : brk * sp.brake * line * (front ? 0.31 : 0.19) + (!front && I.hb ? 3400 : 0); if (front && !lost && (i ? wy > 0 : wy < 0)) wh[w + 4] += esc * 1600; if (thr < 0.02 && brk < 0.02 && Math.abs(lonV) < 0.6) wh[w + 4] = 900;
      wh[w + 5] = mu * (0.5 + 0.5 * tp) * (loose ? 1 + (sp.id === 'rubezh' ? 0.22 : 0) : sp.grip * (front ? 1 : 1.06)); wh[w + 6] = loose ? 0.22 : 0.1; wh[w + 7] = loose ? 0.24 : 0.15; wh[w + 8] = su.roll + (1 - tp) * 0.035; wh[w + 9] = 1.3 + ratio * ratio * 0.1 * share; wh[w + 15] = loose ? 1 : 0;
      if (S[o + C.surf + i] === A && this.wet > 0.4) S[o + C.surf + i] = WET;
    }
    const om = s.om; if (dR) { const e = (om[2] - om[3]) * 0.06; om[2] -= e; om[3] += e; } if (dF) { const e = (om[0] - om[1]) * 0.04; om[0] -= e; om[1] += e; }
    s.in[0] = I.assist ? 1 : 0; s.in[1] = I.hb ? 1 : 0; s.in[7] = gear < 0 ? 1 : 0; s.steerTo(steer);
  }
  carStep(dt) {
    const S = this.S, o = OC, near = this.near, s = this.soft, p = s.p, BX = s.BX, q = s.box, a = this.carBox(this.a), mg = 0.15 + this.speed * dt * 2, low = S[o + 1] - this.spec.cg + CLIMB, high = low + this.spec.body.H; let k = 0; a.hx += mg; a.hz += mg;
    const put = (b, y0, y1, r) => { const w = k * 12; BX[w] = b.x; BX[w + 1] = b.z; BX[w + 2] = b.c; BX[w + 3] = b.s; BX[w + 4] = b.hx; BX[w + 5] = b.hz; BX[w + 6] = y0; BX[w + 7] = y1; BX[w + 8] = r; BX[w + 9] = BX[w + 10] = BX[w + 11] = 0; q.fill(0, k * 10, k * 10 + 10); q[k * 10] = b.x; q[k * 10 + 1] = b.z; };
    for (const b of near.boxes) {
      if (k > 13) break; if (b.y1 <= low || b.y0 >= high) continue; const dx = b.x - a.x, dz = b.z - a.z, r = b.r + 3.6; if (dx * dx + dz * dz > r * r || (b.pk && this.woken(b.pk)) || !sat(a, b)) continue;
      if (b.pk) { this.wake(b); continue; } put(b, b.y0, b.y1, b.hx < 0.35 && b.hz < 0.35 ? Math.max(b.hx, b.hz) : 0); k++;
    }
    const k0 = k; for (let i = 0; i < NT + NP && k < 24; i++) { // машины потока: подвижные коробки со своей массой и сминаемыми стенками
      const t = OT + i * T.size; if (!S[t]) continue; const dx = S[t + T.x] - S[o], dz = S[t + T.z] - S[o + 2], tp = TRAFFIC[S[t + T.type]], r = tp.hl + 4; if (dx * dx + dz * dz > r * r || Math.abs(S[t + T.y] + 0.6 - S[o + 1]) > tp.body.H || !sat(a, this.trBox(t, this.b))) continue;
      const b = this.b, e = k * 10; b.x = S[t + T.x]; b.z = S[t + T.z]; b.hx = tp.hw; b.hz = tp.hl; put(b, S[t + T.y] + 0.12, S[t + T.y] + tp.body.H, 0); BX[k * 12 + 9] = 1; BX[k * 12 + 10] = 1 / tp.mass; BX[k * 12 + 11] = 3 / tp.mass / (tp.hl * tp.hl + tp.hw * tp.hw);
      q[e + 2] = S[t + T.yaw]; if (S[t] === 1) { q[e + 3] = Math.sin(q[e + 2]) * S[t + T.v]; q[e + 4] = Math.cos(q[e + 2]) * S[t + T.v]; } else { q[e + 3] = S[t + T.vx]; q[e + 4] = S[t + T.vz]; q[e + 5] = S[t + T.wy]; } for (let c = 0; c < 4; c++) q[e + 6 + c] = S[t + T.crush + c]; this.bk[k++] = t;
    }
    s.cfg[3] = k; if (this.rest(k - k0)) { this.drive(dt); return; }
    const roofY = S[o + 1] + 0.1; // на ровном месте верх машины до земли не достаёт
    for (let i = 0; i < s.n; i++) { const x = p[i * 3], z = p[i * 3 + 2]; if (p[i * 3 + 1] > roofY && S[o + 4] * S[o + 4] < 2 && this.fr.Y?.[1] > 0.95 && Math.abs(x - S[o]) < 3 && Math.abs(z - S[o + 2]) < 3) { s.G[i * 4] = s.G[i * 4 + 2] = 0; s.G[i * 4 + 1] = 1; s.G[i * 4 + 3] = -1e3; continue; } ground(x, z, p[i * 3 + 1] + 0.35, near); const g = i * 4; s.G[g] = GR.nx; s.G[g + 1] = GR.ny; s.G[g + 2] = GR.nz; s.G[g + 3] = GR.nx * x + GR.ny * GR.y + GR.nz * z; }
    for (let i = 0; i < 4; i++) { const u = s.wn[i * 4] * 3, v = s.wn[i * 4 + 1] * 3, x = (p[u] + p[v]) / 2, z = (p[u + 2] + p[v + 2]) / 2, w = i * 24 + 11; ground(x, z, (p[u + 1] + p[v + 1]) / 2 - this.spec.R + CLIMB + 0.08, near); s.wh[w] = GR.nx; s.wh[w + 1] = GR.ny; s.wh[w + 2] = GR.nz; s.wh[w + 3] = GR.nx * x + GR.ny * GR.y + GR.nz * z; S[o + C.surf + i] = GR.s; }
    this.drive(dt); s.step();
    for (let i = k0; i < k; i++) { // толчок и вмятина возвращаются машине потока
      const t = this.bk[i], e = i * 10, vx = S[t] === 1 ? Math.sin(S[t + T.yaw]) * S[t + T.v] : S[t + T.vx], vz = S[t] === 1 ? Math.cos(S[t + T.yaw]) * S[t + T.v] : S[t + T.vz]; if (Math.abs(q[e + 3] - vx) + Math.abs(q[e + 4] - vz) < 0.02) continue;
      this.crash(t); S[t + T.vx] = q[e + 3]; S[t + T.vz] = q[e + 4]; S[t + T.wy] = q[e + 5]; for (let c = 0; c < 4; c++) S[t + T.crush + c] = q[e + 6 + c];
    }
    this.fluids(dt); this.pull(); const u = s.out, J = u[0];
    if (J > 0 && u[1] > 1.2) { this.emit('hit', u[2] / J, u[3] / J, u[4] / J, u[1], J / 1000); if (S[0] - S[o + C.hitT] > 120 || u[1] > S[o + C.hitV]) S[o + C.hitV] = u[1]; S[o + C.hitT] = S[0]; } else if (u[5] > 4) this.emit('spark', u[12], u[13] + 0.03, u[14], u[5], 0.4);
    let on = 0; for (let i = 0; i < 4; i++) { const w = i * 24; S[o + C.load + i] = s.wh[w + 16]; S[o + C.slip + i] = s.wh[w + 17]; if (s.wh[w + 16] > 0) on++; } S[o + C.air] = on ? 0 : S[o + C.air] + dt;
  }
  pull() { // положение салона из узлов: на него смотрят камера, приборы, механизмы и копии
    const S = this.S, o = OC, f = this.soft.frame(this.fr), { X, Y, Z } = f; for (let k = 0; k < 3; k++) { S[o + k] = f.o[k]; S[o + 7 + k] = f.u[k]; S[o + 10 + k] = f.w[k]; }
    const tr = X[0] + Y[1] + Z[2]; let x, y, z, w; if (tr > 0) { const r = Math.sqrt(tr + 1) * 2; w = r / 4; x = (Y[2] - Z[1]) / r; y = (Z[0] - X[2]) / r; z = (X[1] - Y[0]) / r; } else if (X[0] > Y[1] && X[0] > Z[2]) { const r = Math.sqrt(1 + X[0] - Y[1] - Z[2]) * 2; w = (Y[2] - Z[1]) / r; x = r / 4; y = (Y[0] + X[1]) / r; z = (Z[0] + X[2]) / r; } else if (Y[1] > Z[2]) { const r = Math.sqrt(1 + Y[1] - X[0] - Z[2]) * 2; w = (Z[0] - X[2]) / r; x = (Y[0] + X[1]) / r; y = r / 4; z = (Z[1] + Y[2]) / r; } else { const r = Math.sqrt(1 + Z[2] - X[0] - Y[1]) * 2; w = (X[1] - Y[0]) / r; x = (Z[0] + X[2]) / r; y = (Z[1] + Y[2]) / r; z = r / 4; }
    S[o + 3] = x; S[o + 4] = y; S[o + 5] = z; S[o + 6] = w; for (let i = 0; i < 4; i++) { S[o + C.om + i] = this.soft.om[i]; S[o + C.ang + i] = this.soft.ang[i]; }
  }
  rest(cars) { // стоящая машина, на которую ничто не действует, не считается
    const S = this.S, o = OC, s = this.soft, I = this.in, still = s.out[6] < 0.05 && I.thr < 0.02 && I.steer === 0 && !cars && !this.mech.some(m => (m.t === 'lift' || m.t === 'bridge') && S[OM + this.mech.indexOf(m) * M.size + M.val] % 1); S[o + C.still] = still ? S[o + C.still] + 1 : 0; if (S[o + C.still] < 60) return false;
    if (S[o + C.still] === 60) { s.v.fill(0); s.om.fill(0); this.pull(); } return true;
  }
  assess() { // смещение узлов относительно салона и что из этого следует: вмятины, механика, оторванные детали
    this.pull(); const S = this.S, o = OC, s = this.soft, D = this.disp, R = s.rest, p = s.p, { X, Y, Z } = this.fr, mon = s.ch.mon, sp = this.spec; s.e.stats();
    for (let i = 0; i < s.n * 3; i += 3) { const x = p[i] - S[o], y = p[i + 1] - S[o + 1], z = p[i + 2] - S[o + 2]; D[i] = x * X[0] + y * X[1] + z * X[2] - R[i]; D[i + 1] = x * Y[0] + y * Y[1] + z * Y[2] - R[i + 1]; D[i + 2] = x * Z[0] + y * Z[1] + z * Z[2] - R[i + 2]; }
    const avg = (a, k, g) => { let q = 0, n = 0; for (const i of a) { const d = D[i * 3 + k]; if (Math.abs(d) < 2.6) { q += d * g; n++; } } return n ? q / n : 0; }, most = (a, k, g) => { let q = 0; for (const i of a) { const d = D[i * 3 + k] * g; if (d > q && d < 2.6) q = d; } return q; }, cr = o + C.crush, set = (k, v) => { v = v < 0.02 ? 0 : v; if (v > S[cr + k]) S[cr + k] = v; };
    set(0, Math.max(avg(mon.fl, 2, -1), avg(mon.fr, 2, -1))); set(1, Math.max(avg(mon.rl, 2, 1), avg(mon.rr, 2, 1))); set(2, most(mon.l, 0, -1)); set(3, most(mon.r, 0, 1)); const mid = a => { const q = a.map(i => -D[i * 3 + 2]).sort((x, y) => x - y); return q[q.length >> 1]; }; this.crushNow = [mid(mon.fl), mid(mon.fr)];
    for (let i = 0; i < 4; i++) { const a = s.wn[i * 4] * 3, b = s.wn[i * 4 + 1] * 3, h = Math.hypot(D[a] + D[b], D[a + 2] + D[b + 2]) / 2, v = clamp((h - 0.05) / 0.3, 0, 1); S[o + C.comp + i] = (D[a + 1] + D[b + 1]) / 2 + this.c0[i]; if (v > S[o + C.susp + i]) S[o + C.susp + i] = v; if (h > 0.62 || Math.abs(S[o + C.comp + i]) > 0.6 || this.loose(i)) { if (!s.off[i]) { s.e.lose(i); this.off(8 + i, a); } } }
    for (let i = 0; i < 8; i++) if (s.gone(PARTS[i])) this.off(i, s.ch.byName[PARTS[i]].n[0] * 3);
    this.wreckage();
  }
  loose(i) { const s = this.soft, id = WHEEL[i], gone = n => { const k = s.part(n + id); return s.pm[k] === 0 && s.pb[k] >= 1; }; return s.pb[s.part('armLow' + id)] >= 1 && s.pb[s.part('armUp' + id)] >= 0.99 && gone('tie'); }
  wreckage() { // состояние узлов и агрегатов считается из деформаций и лопнувших балок
    const S = this.S, o = OC, s = this.soft, { pd, pb, pm, pm0 } = s, i = n => s.part(n), bad = (n, d0, d1) => { const k = i(n); return k < 0 ? 0 : clamp(Math.max((pd[k] - d0) / (d1 - d0), pb[k] * 1.5), 0, 1); }, up = (k, v) => { if (v > S[o + k]) S[o + k] = v; }, held = n => { const k = i(n); return k < 0 || !pm0[k] ? 1 : pm[k] / pm0[k]; }, blk = s.ch.mon.eng, D = this.disp;
    let shift = 0; for (const n of blk) shift += Math.hypot(D[n * 3], D[n * 3 + 1], D[n * 3 + 2]) / blk.length;
    up(C.eng, clamp(Math.max((shift - 0.12) / 0.75, bad('engine', 0.01, 0.12), bad('head', 0.03, 0.3) * 0.5, held('engine') < 0.25 ? 0.7 : 0), 0, 1)); up(C.gbx, clamp(Math.max(bad('gearbox', 0.004, 0.07), (0.75 - held('gearbox')) * 1.2), 0, 1));
    const cut = s.cut, broke = (n) => { const k = i(n); return k >= 0 && pb[k] > 0; }, dead = broke('driveshaft') && pb[i('driveshaft')] > 0.6 || (i('driveshaft') >= 0 && s.gone('driveshaft')); for (let w = 0; w < 4; w++) cut[w] = (i('shaft' + WHEEL[w]) >= 0 && broke('shaft' + WHEEL[w])) || (w > 1 && dead) ? 1 : 0;
    this.leak = clamp(Math.max(bad('radiator', 0.03, 0.4), pb[i('coolantHose')] * 0.8, (0.6 - held('radiator')) * 1.2, bad('coolantTank', 0.05, 0.5) * 0.5), 0, 1); this.oilLeak = clamp(Math.max(bad('oilPan', 0.05, 0.4), bad('engine', 0.03, 0.2)), 0, 1); this.line = [0, 0]; for (let w = 0; w < 4; w++) if (broke('brakeHose' + WHEEL[w]) || s.off[w]) this.line[w === 0 || w === 3 ? 0 : 1] = 1;
    let n = 0; for (const p of s.ch.parts) if (pm0[p.i] && !pm[p.i] && !/^(hub|disc|caliper|rim|tyre)/.test(p.base)) n++; for (let w = 0; w < 4; w++) n += s.off[w]; if (n > S[o + C.lost]) S[o + C.lost] = n;
    let ds = 0; for (const [q, sd] of [[0, 'L'], [1, 'R']]) { const k = i('door' + sd), l = pb[k]; let bent = 0; for (const j of s.ch.byName['pillarB' + sd].n.slice(0, 4)) bent = Math.max(bent, Math.hypot(D[j * 3], D[j * 3 + 2])); ds += (s.gone('door' + sd) ? 3 : pm[k] < pm0[k] * 0.72 ? 2 : bent > 0.09 || pd[k] > 0.1 ? 1 : 0) * 4 ** q; } if (ds > S[o + C.doors]) S[o + C.doors] = ds; // 0 цела, 1 заклинена, 2 болтается, 3 оторвана
    for (const g of GLASS) { const k = i(g), bit = 1 << GLASS.indexOf(g); if (k >= 0 && !(S[o + C.glass] & bit) && (pb[k] > 0.35 || s.gone(g))) { S[o + C.glass] |= bit; const a = s.ch.parts[k].n[0] * 3; this.emit('glass', s.p[a], s.p[a + 1], s.p[a + 2], k); } }
  }
  fluids(dt) { // жидкости, температура, шины и тормоза: меняются со временем
    const S = this.S, o = OC, s = this.soft, load = S[o + C.thr] * S[o + C.rpm] / this.spec.redline, run = S[o + C.eng] < 1; if (this.leak > 0.02) S[o + C.cool] = Math.max(0, S[o + C.cool] - this.leak * 0.09 * dt); if (this.oilLeak > 0.02) S[o + C.oil] = Math.max(0, S[o + C.oil] - this.oilLeak * 0.05 * dt);
    const T = S[o + C.temp], fan = (0.35 + Math.min(1, this.speed / 25)) * S[o + C.cool] * (1 - 0.7 * clamp(S[o + C.crush] / 0.5, 0, 1)); S[o + C.temp] = clamp(T + ((run ? 0.35 + load * 1.9 : 0) - fan * Math.max(0, T - 84) * 0.22 - (T - 20) * 0.0016) * dt, 20, 160);
    if (T > 126 && run) S[o + C.eng] = Math.min(1, S[o + C.eng] + (T - 126) * 0.0035 * dt); if (S[o + C.oil] < 0.15 && run) S[o + C.eng] = Math.min(1, S[o + C.eng] + 0.03 * load * dt); for (let c = 0; c < 2; c++) if (this.line[c]) S[o + C.brk2 + c] = Math.max(0, S[o + C.brk2 + c] - 1.4 * dt);
    for (let i = 0; i < 4; i++) { const k = s.part('tyre' + WHEEL[i]), w = i * 24, tp = o + C.tp + i; if (S[tp] === 1 && (s.pb[k] > 0.05 || s.wh[w + 19] > 13 || s.off[i] || S[o + C.susp + i] > 0.75)) { S[tp] = 0.999; const a = s.wn[w / 6] * 3; this.emit('puncture', s.p[a], s.p[a + 1], s.p[a + 2], i); } if (S[tp] < 1) S[tp] = Math.max(0, S[tp] - 0.8 * dt); }
  }
  off(part, a) { const S = this.S, q = OC + C.parts, p = this.soft.p; if (S[q] & (1 << part)) return; S[q] |= 1 << part; this.emit('part', p[a], p[a + 1], p[a + 2], part, this.speed); }
  carBox(b) { // прямоугольник кузова с учётом смятия
    const S = this.S, o = OC, bd = this.spec.body, f = this.fwd(), l = Math.max(0.05, Math.hypot(f[0], f[2])), s = f[0] / l, c = f[2] / l, k = o + C.crush, dz = (S[k + 1] - S[k]) / 2, dx = (S[k + 3] - S[k + 2]) / 2;
    b.c = c; b.s = s; b.hz = (bd.L - S[k] - S[k + 1]) / 2 * Math.max(0.45, l); b.hx = (bd.W - S[k + 2] - S[k + 3]) / 2; b.x = S[o] + dx * c + dz * s; b.z = S[o + 2] - dx * s + dz * c; return b;
  }
  // ---------- машины потока против машины игрока и друг друга
  trBox(t, b) { const S = this.S, p = TRAFFIC[S[t + T.type]], k = t + T.crush, y = S[t + T.yaw], dz = (S[k + 1] - S[k]) / 2, dx = (S[k + 3] - S[k + 2]) / 2; b.c = Math.cos(y); b.s = Math.sin(y); b.hz = p.hl - (S[k] + S[k + 1]) / 2; b.hx = p.hw - (S[k + 2] + S[k + 3]) / 2; b.x = S[t + T.x] + dx * b.c + dz * b.s; b.z = S[t + T.z] - dx * b.s + dz * b.c; return b; }
  crash(t) { const S = this.S; if (S[t] === 1) { S[t] = 2; S[t + T.blink] = 2; S[t + T.stuck] = 0; S[t + T.vx] = Math.sin(S[t + T.yaw]) * S[t + T.v]; S[t + T.vz] = Math.cos(S[t + T.yaw]) * S[t + T.v]; S[t + T.wy] = 0; } }
  woken(key) { const S = this.S; for (let i = NT; i < NT + NP; i++) { const t = OT + i * T.size; if (S[t] && S[t + T.key] === key) return true; } return false; }
  wake(b) { // припаркованная машина оживает при первом касании
    const S = this.S; let k = -1; for (let i = NT; i < NT + NP && k < 0; i++) if (!S[OT + i * T.size]) k = i; if (k < 0) k = NT + ((S[W.debris] + b.pk) % NP); const t = OT + k * T.size;
    S.fill(0, t, t + T.size); S[t] = 3; S[t + T.type] = b.type; S[t + T.e] = -1; S[t + T.x] = b.x; S[t + T.y] = b.y0; S[t + T.z] = b.z; S[t + T.yaw] = b.yaw; S[t + T.key] = b.pk; S[t + T.hue] = b.hue;
  }
  spawnTraffic(i, first) { // машина ставится на случайную дорогу рядом с игроком, но вне прямой видимости
    const S = this.S, t = OT + i * T.size, px = S[OC], pz = S[OC + 2], ci = cellOf(px), cj = cellOf(pz);
    for (let k = 0; k < 12; k++) {
      const ni = clamp(ci + Math.floor(this.rnd() * 6) - 2, 0, N - 1), nj = clamp(cj + Math.floor(this.rnd() * 6) - 2, 0, N - 1), n = ni + nj * N, ad = adj[n]; if (!ad.length) continue;
      const q = ad[Math.floor(this.rnd() * ad.length)], e = edges[q.e], s = 12 + this.rnd() * (e.len - 30), d = this.rnd() < 0.5 ? 5.25 : 1.75, fx = e.axis ? 0 : q.d, fz = e.axis ? q.d : 0, x = nodes[n].x + fx * s - fz * d, z = nodes[n].z + fz * s + fx * d, r = Math.hypot(x - px, z - pz); if (r < (first ? 22 : 160) || r > 320) continue;
      let busy = false; for (let j = 0; j < NT; j++) { const u = OT + j * T.size; if (j !== i && S[u] && Math.hypot(S[u + T.x] - x, S[u + T.z] - z) < 14) busy = true; } if (busy) continue;
      S.fill(0, t, t + T.size); let c = this.rnd(), ty = 0; while (ty < TRAFFIC.length - 1 && (c -= TRAFFIC[ty].share) > 0) ty++;
      S[t] = 1; S[t + T.type] = ty; S[t + T.e] = q.e; S[t + T.dir] = q.d; S[t + T.s] = s; S[t + T.d] = S[t + T.dT] = d; S[t + T.v] = e.v * 0.6; S[t + T.hue] = this.rnd(); S[t + T.x] = x; S[t + T.z] = z; S[t + T.y] = edgeY(e, q.d > 0 ? s : e.len - s); S[t + T.yaw] = Math.atan2(fx, fz); this.plan(i, q.to); return;
    }
    if (first) S[t] = 0;
  }
  plan(i, from) { // новый маршрут A* от узла from, SI хранит узлы пути
    const S = this.S, t = OT + i * T.size, R = this.routeTmp, blk = this.blkTmp; for (let e = 0; e < edges.length; e++) blk[e] = this.SI[BLK + e]; let n = 0;
    for (let k = 0; k < 6 && n < 2; k++) { const to = Math.floor(this.rnd() * N * N); if (to !== from && adj[to].length) n = astar(from, to, S[t + T.e], blk, R, ROUTE); }
    if (n < 2) { const q = adj[from].find(q => q.e !== S[t + T.e]) || adj[from][0]; R[0] = from; R[1] = q.to; n = 2; }
    for (let k = 0; k < n; k++) this.SI[i * ROUTE + k] = R[k]; S[t + T.ri] = 0; S[t + T.rn] = n;
  }
  turn(i) { // следующее ребро и поворот: -1 направо, 0 прямо, 1 налево
    const S = this.S, t = OT + i * T.size, r = this.SI, k = i * ROUTE + S[t + T.ri], e = edges[S[t + T.e]], q = edgeBetween(r[k], r[k + 1]), n = edges[q.e], fx = e.axis ? 0 : S[t + T.dir], fz = e.axis ? S[t + T.dir] : 0, gx = n.axis ? 0 : q.d, gz = n.axis ? q.d : 0;
    this.nq = q; return Math.sign(Math.round(fz * gx - fx * gz));
  }
  // просвет впереди в коридоре со смещением off вправо. Возвращает расстояние, this.lead: скорость впереди, this.who: 1 поток, 2 препятствие
  gap(i, off, back, dist) {
    const S = this.S, t = OT + i * T.size, me = TRAFFIC[S[t + T.type]], x = S[t + T.x], z = S[t + T.z], y = S[t + T.y], s = this.tc[i * 2], c = this.tc[i * 2 + 1]; let best = dist; this.lead = 0; this.who = 0;
    const test = (ox, oz, oy, hl, hw, os, oc, vx, vz, who) => { if (Math.abs(oy - y) > 3) return; const dx = ox - x, dz = oz - z, al = dx * s + dz * c; if (al < -back || al > dist + 8) return; const la = -dx * c + dz * s - off, cr = Math.abs(os * c - oc * s), co = Math.abs(os * s + oc * c); if (Math.abs(la) > me.hw + hw * co + hl * cr + 0.3) return; const g = al - me.hl - (hl * co + hw * cr); if (g < best) { best = Math.max(g, 0.01); this.lead = vx * s + vz * c; this.who = who; } };
    for (let j = 0; j < NT + NP; j++) { const u = OT + j * T.size; if (j === i || !S[u]) continue; const p = TRAFFIC[S[u + T.type]], mv = S[u] === 1; test(S[u + T.x], S[u + T.z], S[u + T.y], p.hl, p.hw, this.tc[j * 2], this.tc[j * 2 + 1], mv ? this.tc[j * 2] * S[u + T.v] : S[u + T.vx], mv ? this.tc[j * 2 + 1] * S[u + T.v] : S[u + T.vz], mv ? 1 : 2); }
    const bd = this.spec.body, f = this.fwd(), o = OC; test(S[o], S[o + 2], S[o + 1] - 0.5, bd.L / 2, bd.W / 2, f[0], f[2], S[o + 7], S[o + 9], 2);
    for (const g of this.ghosts) { const k = Math.min(S[0], g.n) * CH, d = g.d, qx = d[k + 3], qy = d[k + 4], qz = d[k + 5], qw = d[k + 6], b = CARS[g.car].body, fx = 2 * (qx * qz + qw * qy), fz = 1 - 2 * (qx * qx + qy * qy), v = S[0] < g.n ? d[k + 7] : 0; test(d[k], d[k + 2], d[k + 1] - 0.5, b.L / 2, b.W / 2, fx, fz, fx * v, fz * v, 2); }
    return best;
  }
  stepTraffic() {
    const S = this.S, tick = S[0], tc = this.tc; if (this.mode === 'crash' && !S[OT + NT * T.size]) return;
    for (let i = 0; i < NT + NP; i++) { const y = S[OT + i * T.size + T.yaw]; tc[i * 2] = Math.sin(y); tc[i * 2 + 1] = Math.cos(y); }
    if (tick % 30 === 0) { this.SI.fill(0, BLK); for (let i = 0; i < NT; i++) { const t = OT + i * T.size; if (S[t] === 2 && S[t + T.e] >= 0) this.SI[BLK + S[t + T.e]] = 1; } }
    for (let i = 0; i < NT + NP; i++) {
      const t = OT + i * T.size; if (!S[t]) { if (i < NT && this.mode !== 'crash' && tick % 60 === i % 60) this.spawnTraffic(i, false); continue; } if (S[t] !== 1) { this.wreck(i, t); continue; }
      if ((tick + i) % 30 === 0 && Math.hypot(S[t + T.x] - S[OC], S[t + T.z] - S[OC + 2]) > 345) { this.spawnTraffic(i, false); continue; }
      const e = edges[S[t + T.e]], dir = S[t + T.dir], conn = S[t + T.conn]; let v0 = e.v, v = S[t + T.v], red = 1e9;
      if (!conn && (tick + i) % 30 === 7) { const ri = S[t + T.ri], rn = S[t + T.rn]; for (let k = ri; k < Math.min(ri + 3, rn - 1); k++) { const q = edgeBetween(this.SI[i * ROUTE + k], this.SI[i * ROUTE + k + 1]); if (q && this.SI[BLK + q.e] && q.e !== S[t + T.e]) { this.plan(i, this.SI[i * ROUTE + ri]); break; } } }
      if (!conn && S[t + T.ri] + 1 >= S[t + T.rn]) this.plan(i, this.SI[i * ROUTE + S[t + T.ri]]);
      const turn = this.turn(i), nq = this.nq, rest = e.len - 9.5 - S[t + T.s];
      if (!conn) {
        const sg = signal(nodes[this.SI[i * ROUTE + S[t + T.ri]]], e.axis, tick); if (rest > -0.5 && (sg === 2 || (sg === 1 && rest > v * v / 7))) red = Math.max(rest - 1.5 - TRAFFIC[S[t + T.type]].hl, 0.01);
        if (turn) v0 = Math.min(v0, Math.sqrt(36 + 5 * Math.max(0, rest)));
        S[t + T.blink] = rest < 45 ? turn : 0;
      } else if (turn) v0 = 6.5;
      let g = this.gap(i, 0, 0, 62); const lead = this.lead, who = this.who; if (who === 1 && S[t + T.stuck] > 480) g = 62;
      // перестроение: медленный или стоящий впереди, либо нужный ряд перед поворотом
      if (!conn && Math.abs(S[t + T.dT] - S[t + T.d]) < 0.1) {
        const d = S[t + T.d], blocked = who && g < 34 && lead < v0 * 0.45 && red > g + 25, free = to => { const b = this.gap(i, to - d, to < 0 ? 0 : 11, to < 0 ? 58 : 26); return b >= (to < 0 ? 58 : 26); };
        if (blocked && (who === 2 || S[t + T.stuck] > 40)) { const alt = d > 3 ? [1.75, -1.75] : d > 0 ? [5.25, -1.75] : [1.75, 5.25]; for (const a of alt) if ((a > 0 || S[t + T.stuck] > 90) && rest > 24 && free(a)) { S[t + T.dT] = a; break; } }
        else if (d < 0 && free(1.75)) S[t + T.dT] = 1.75;
        else if (turn && rest > 25 && rest < 90 && d !== (turn < 0 ? 5.25 : 1.75) && free(turn < 0 ? 5.25 : 1.75)) S[t + T.dT] = turn < 0 ? 5.25 : 1.75;
        if (S[t + T.dT] !== d) S[t + T.blink] = S[t + T.dT] > d ? -1 : 1;
      }
      if (S[t + T.d] < 0 || Math.abs(S[t + T.dT] - S[t + T.d]) > 0.1) v0 = Math.min(v0, 9);
      const idm = (gap, dv) => { const ss = 2.2 + Math.max(0, v * 1.2 + v * dv / 5.5); return (ss / gap) * (ss / gap); };
      let a = 2.4 * (1 - Math.pow(v / v0, 4) - Math.max(g < 62 ? idm(g, v - lead) : 0, red < 60 ? idm(red + 1.4, v) : 0)); a = clamp(a, -8.5, 2.4);
      v = Math.max(0, v + a * DT); if (g < 1 && who) v = 0; S[t + T.v] = v; S[t + T.brake] = a < -0.7 || v < 0.3 ? 1 : 0; S[t + T.ang] += v / TRAFFIC[S[t + T.type]].R * DT;
      S[t + T.stuck] = v < 0.4 && red > 6 ? S[t + T.stuck] + 1 : Math.max(0, S[t + T.stuck] - 3);
      S[t + T.s] += v * DT;
      if (!conn) {
        const dd = S[t + T.dT] - S[t + T.d]; S[t + T.d] += clamp(dd, -1, 1) * Math.min(Math.abs(dd), Math.min(1.6, v * 0.22) * DT);
        if (S[t + T.s] >= e.len - 9.5) { S[t + T.conn] = 1; S[t + T.s] = 0; S[t + T.dT] = turn < 0 ? 5.25 : turn > 0 ? 1.75 : Math.abs(S[t + T.d]) > 3.5 ? 5.25 : 1.75; }
      }
      this.pose(i, t, nq);
    }
    // разбитые машины толкают соседей
    for (let i = 0; i < NT + NP; i++) { const t = OT + i * T.size; if (S[t] < 2 || Math.hypot(S[t + T.vx], S[t + T.vz]) < 0.5) continue; this.trBox(t, this.a); for (let j = 0; j < NT + NP; j++) { const u = OT + j * T.size; if (i === j || !S[u] || Math.abs(S[u + T.x] - S[t + T.x]) > 14 || Math.abs(S[u + T.z] - S[t + T.z]) > 14 || Math.abs(S[u + T.y] - S[t + T.y]) > 2.5) continue; if (!sat(this.a, this.trBox(u, this.b))) continue; this.crash(u); const p = TRAFFIC[S[t + T.type]], q = TRAFFIC[S[u + T.type]], vn = (S[t + T.vx] - S[u + T.vx]) * HIT.nx + (S[t + T.vz] - S[u + T.vz]) * HIT.nz, k = q.mass / (p.mass + q.mass); S[t + T.x] += HIT.nx * HIT.pen * k; S[t + T.z] += HIT.nz * HIT.pen * k; S[u + T.x] -= HIT.nx * HIT.pen * (1 - k); S[u + T.z] -= HIT.nz * HIT.pen * (1 - k); if (vn < 0) { const J = -1.15 * vn / (1 / p.mass + 1 / q.mass); S[t + T.vx] += J / p.mass * HIT.nx; S[t + T.vz] += J / p.mass * HIT.nz; S[u + T.vx] -= J / q.mass * HIT.nx; S[u + T.vz] -= J / q.mass * HIT.nz; const qx = HIT.px - S[u + T.x], qz = HIT.pz - S[u + T.z]; S[u + T.wy] -= (qz * HIT.nx - qx * HIT.nz) * J / (q.mass / 3 * (q.hl * q.hl + q.hw * q.hw)); if (vn < -2) this.emit('hit', HIT.px, S[t + T.y] + 0.6, HIT.pz, -vn, J / 1000); } this.trBox(t, this.a); } }
  }
  pose(i, t, nq) { // положение на полосе или на дуге перекрёстка
    const S = this.S, e = edges[S[t + T.e]], dir = S[t + T.dir], fx = e.axis ? 0 : dir, fz = e.axis ? dir : 0, a = nodes[dir > 0 ? e.a : e.b], d = S[t + T.d]; let x, z, yaw = Math.atan2(fx, fz), y = 0, s = S[t + T.s];
    if (!S[t + T.conn]) { x = a.x + fx * s - fz * d; z = a.z + fz * s + fx * d; y = edgeY(e, dir > 0 ? s : e.len - s); const dd = S[t + T.dT] - d; if (Math.abs(dd) > 0.05) yaw -= clamp(dd, -1, 1) * 0.12 * Math.min(1, S[t + T.v] / 5); }
    else {
      const n = edges[nq.e], b = nodes[this.SI[i * ROUTE + S[t + T.ri]]], gx = n.axis ? 0 : nq.d, gz = n.axis ? nq.d : 0, d2 = S[t + T.dT], x0 = b.x - fx * 9.5 - fz * d, z0 = b.z - fz * 9.5 + fx * d, x2 = b.x + gx * 9.5 - gz * d2, z2 = b.z + gz * 9.5 + gx * d2, st = Math.abs(fx * gx + fz * gz) > 0.5, x1 = st ? (x0 + x2) / 2 : fx ? x2 : x0, z1 = st ? (z0 + z2) / 2 : fx ? z0 : z2;
      const len = st ? Math.hypot(x2 - x0, z2 - z0) : 0.811 * (Math.abs(x2 - x0) + Math.abs(z2 - z0)), u = Math.min(1, s / len), w = 1 - u; x = w * w * x0 + 2 * w * u * x1 + u * u * x2; z = w * w * z0 + 2 * w * u * z1 + u * u * z2; yaw = Math.atan2(w * (x1 - x0) + u * (x2 - x1), w * (z1 - z0) + u * (z2 - z1));
      if (s >= len) { S[t + T.e] = nq.e; S[t + T.dir] = nq.d; S[t + T.s] = 9.5 + s - len; S[t + T.d] = d2; S[t + T.conn] = 0; S[t + T.ri]++; }
    }
    S[t + T.x] = x; S[t + T.y] = y; S[t + T.z] = z; S[t + T.yaw] = yaw; S[t + T.vx] = Math.sin(yaw) * S[t + T.v]; S[t + T.vz] = Math.cos(yaw) * S[t + T.v];
  }
  wreck(i, t) { // после удара машина потока это плоское твёрдое тело с трением
    const S = this.S; let vx = S[t + T.vx], vz = S[t + T.vz]; const v = Math.hypot(vx, vz), p = TRAFFIC[S[t + T.type]];
    if (v < 0.05 && Math.abs(S[t + T.wy]) < 0.05) {
      S[t + T.vx] = S[t + T.vz] = S[t + T.wy] = 0; S[t + T.stuck]++;
      if (S[t] === 2 && S[t + T.stuck] > 240 && !S[t + T.conn] && Math.max(S[t + T.crush], S[t + T.crush + 1], S[t + T.crush + 2], S[t + T.crush + 3]) < 0.07) { // лёгкий удар: возвращается в поток
        const e = edges[S[t + T.e]], dir = S[t + T.dir], fx = e.axis ? 0 : dir, fz = e.axis ? dir : 0, a = nodes[dir > 0 ? e.a : e.b], dx = S[t + T.x] - a.x, dz = S[t + T.z] - a.z, d = -dx * fz + dz * fx, s = dx * fx + dz * fz;
        if (Math.abs(wrapPi(S[t + T.yaw] - Math.atan2(fx, fz))) < 0.5 && d > -1 && d < 7 && s > 9.5 && s < e.len - 12) { S[t] = 1; S[t + T.s] = s; S[t + T.d] = d; S[t + T.dT] = d > 3.5 ? 5.25 : 1.75; S[t + T.v] = 0; S[t + T.stuck] = 0; S[t + T.blink] = 0; }
      }
      return;
    }
    const s = Math.sin(S[t + T.yaw]), c = Math.cos(S[t + T.yaw]), lo = vx * s + vz * c, la = vx * c - vz * s, f = 1 - Math.min(1, (lerp(7.5, 4.5, this.wet) * DT) / Math.max(v, 1e-6)); let nl = lo * (f * 0.4 + 0.6), na = la * f; if (v < 0.6) nl = na = 0;
    vx = nl * s + na * c; vz = nl * c - na * s; S[t + T.wy] *= 1 - Math.min(1, 3.2 * DT); if (Math.abs(S[t + T.wy]) < 0.06) S[t + T.wy] = 0;
    S[t + T.x] += vx * DT; S[t + T.z] += vz * DT; S[t + T.yaw] += S[t + T.wy] * DT; S[t + T.vx] = vx; S[t + T.vz] = vz; S[t + T.ang] += nl / p.R * DT;
    const nb = this.city.gather(S[t + T.x], S[t + T.z], p.hl + 1, this.nearB); ground(S[t + T.x], S[t + T.z], S[t + T.y] + 1, nb); S[t + T.y] += clamp(GR.y - S[t + T.y], -9 * DT, 3 * DT); const a = this.trBox(t, this.a);
    for (const b of nb.boxes) { if (b.pk || b.y1 < S[t + T.y] + 0.3 || b.y0 > S[t + T.y] + 1.4 || !sat(a, b)) continue; const vn = S[t + T.vx] * HIT.nx + S[t + T.vz] * HIT.nz; S[t + T.x] += HIT.nx * HIT.pen; S[t + T.z] += HIT.nz * HIT.pen; if (vn < 0) { S[t + T.vx] -= 1.2 * vn * HIT.nx; S[t + T.vz] -= 1.2 * vn * HIT.nz; } this.trBox(t, a); }
  }
  // ---------- мелкие тела: конусы, бочки, ящики и оторванные детали
  spawnProps(p) {
    const S = this.S, R = makeRng(this.seed + 77), put = (i, type, x, z) => { const b = OB + i * B.size; S[b] = type; S[b + 1] = x; S[b + 2] = bodyDim(type)[1] + 0.15; S[b + 3] = z; S[b + 7] = R() * 6; S[b + 13] = 0; };
    if (this.level) { const [ox, oz] = this.level.origin, h = this.level.half, [sx, sz] = this.level.start; for (let i = 0; i < 10; i++) { const k = i % 2 ? 1 : -1; put(i, 1 + (i % 3), ox + k * (h[0] - 3 - R() * 2), oz + h[1] - 6 - R() * 90); } for (let i = 0; i < 6; i++) put(10 + i, 1, ox + sx + (i % 2 ? 4 : -4) * Math.abs(Math.cos(this.level.start[2])) + (i >> 1) * 5 * Math.sin(this.level.start[2]), oz + sz + (i % 2 ? 4 : -4) * Math.abs(Math.sin(this.level.start[2])) + (i >> 1) * 5 * Math.cos(this.level.start[2])); }
    else if (this.mode === 'crash') { for (let i = 0; i < 16; i++) put(i, 1, TEST.x + (i % 2 ? 6 : -6), TEST.z - 60 - (i >> 1) * 12); for (let i = 0; i < 10; i++) put(16 + i, 2 + (i % 2), TEST.x - 30 - (i % 5) * 1.1, TEST.z - 60 - (i / 5 | 0) * 1.2); }
    else for (let i = 0; i < 12; i++) put(i, 1 + (i % 2), p[0] - 4.5, p[1] + 14 + i * 2.2);
  }
  stepBodies() {
    const S = this.S, o = OC, a = this.carBox(this.a), cy = S[o + 1];
    for (let i = 0; i < NB; i++) {
      const b = OB + i * B.size, ty = S[b]; if (!ty) continue; const [r, hh, mass] = bodyDim(ty), dx = S[b + 1] - a.x, dz = S[b + 3] - a.z;
      if (dx * dx + dz * dz < 14 && Math.abs(S[b + 2] - cy) < 1.1 && !(ty >= 10 && S[0] - S[o + C.hitT] < 14)) {
        const u = dx * a.c - dz * a.s, w = dx * a.s + dz * a.c, cu = clamp(u, -a.hx, a.hx), cw = clamp(w, -a.hz, a.hz); let eu = u - cu, ew = w - cw, d = Math.hypot(eu, ew);
        if (d < r) {
          if (d < 1e-4) { const pu = a.hx - Math.abs(u), pw = a.hz - Math.abs(w); eu = pu < pw ? Math.sign(u) || 1 : 0; ew = pu < pw ? 0 : Math.sign(w) || 1; d = pu < pw ? -pu : -pw; } else { eu /= d; ew /= d; }
          const nx = eu * a.c + ew * a.s, nz = -eu * a.s + ew * a.c, rx = S[b + 1] - S[o], rz = S[b + 3] - S[o + 2], cvx = S[o + 7] + S[o + 11] * rz, cvz = S[o + 9] - S[o + 11] * rx, rv = (cvx - S[b + 4]) * nx + (cvz - S[b + 6]) * nz;
          S[b + 1] += nx * (r - d); S[b + 3] += nz * (r - d); S[b + 13] = 0;
          if (rv > 0) { const j = rv * 1.25; S[b + 4] += nx * j; S[b + 6] += nz * j; S[b + 5] += Math.min(4.5, rv * 0.22); S[b + 10] += (this.rnd() - 0.5) * rv; S[b + 11] += rv * 0.35 * (this.rnd() - 0.2); S[b + 12] += rv * 0.35 * (this.rnd() - 0.5); S[o + 7] -= nx * j * mass / this.spec.mass; S[o + 9] -= nz * j * mass / this.spec.mass; if (rv > 2) this.emit('prop', S[b + 1], S[b + 2], S[b + 3], ty, rv); }
        }
      }
      if (S[b + 13]) continue; const nb = this.city.gather(S[b + 1], S[b + 3], 1, this.nearB); S[b + 5] -= G0 * DT;
      const ox = S[b + 1], oz = S[b + 3]; S[b + 1] += S[b + 4] * DT; S[b + 2] += S[b + 5] * DT; S[b + 3] += S[b + 6] * DT;
      for (const q of nb.boxes) { if (q.y1 < S[b + 2] || q.y0 > S[b + 2]) continue; const x = S[b + 1] - q.x, z = S[b + 3] - q.z; if (Math.abs(x * q.c - z * q.s) < q.hx + r * 0.5 && Math.abs(x * q.s + z * q.c) < q.hz + r * 0.5) { S[b + 1] = ox; S[b + 3] = oz; S[b + 4] *= -0.3; S[b + 6] *= -0.3; break; } }
      ground(S[b + 1], S[b + 3], S[b + 2] + 0.3, nb); const lie = Math.abs(Math.cos(S[b + 8]) * Math.cos(S[b + 9])), h = GR.y + (ty >= 18 ? lerp(0.33, 0.12, lie) : lerp(r, hh, lie));
      if (S[b + 2] < h) {
        S[b + 2] = h; S[b + 5] = S[b + 5] < -1.2 ? -S[b + 5] * 0.32 : 0; const f = Math.max(0, 1 - 3.2 * DT); S[b + 4] *= f; S[b + 6] *= f; S[b + 10] *= f; S[b + 11] *= f * 0.96; S[b + 12] *= f * 0.96;
        const v = Math.hypot(S[b + 4], S[b + 6]); if (v < 1.4) for (const k of [8, 9]) { const q = Math.round(S[b + k] / (Math.PI / 2)) * Math.PI / 2; S[b + k] += (q - S[b + k]) * 0.18; }
        if (v < 0.12 && S[b + 5] === 0 && Math.abs(S[b + 10]) < 0.1) { S.fill(0, b + 4, b + 7); S.fill(0, b + 10, b + 13); for (const k of [8, 9]) S[b + k] = Math.round(S[b + k] / (Math.PI / 2)) * Math.PI / 2; S[b + 13] = 1; }
      }
      S[b + 7] += S[b + 10] * DT; S[b + 8] += S[b + 11] * DT; S[b + 9] += S[b + 12] * DT;
    }
  }
  // ---------- механизмы уровня
  actors(cb) { // игрок и все копии: x, y, z, скорость, номер (0 игрок)
    const S = this.S, t = S[0]; cb(S[OC], S[OC + 1], S[OC + 2], this.speed, 0);
    for (let i = 0; i < this.ghosts.length; i++) { const g = this.ghosts[i], k = Math.min(t, g.n) * CH; cb(g.d[k], g.d[k + 1], g.d[k + 2], t < g.n ? Math.abs(g.d[k + 7]) : 0, i + 1); }
  }
  isOn(id) { for (let i = 0; i < this.mech.length; i++) if (this.mech[i].id === id) return this.S[OM + i * M.size + M.on] > 0; return false; }
  met(m) { return m.need.every(q => this.isOn(q)) && !(m.not || []).some(q => this.isOn(q)); }
  stepMech() {
    const S = this.S, t = S[0];
    for (let i = 0; i < this.mech.length; i++) {
      const m = this.mech[i], k = OM + i * M.size, w = m.w / 2, d = (m.d ?? m.w) / 2; if (S[k + M.timer] > 0) S[k + M.timer]--;
      if (m.t === 'plate' || m.t === 'button' || m.t === 'radar') {
        let inside = 0, fast = 0; this.actors((x, y, z, v, n) => { if (Math.abs(x - m.x) < w && Math.abs(z - m.z) < d && y - m.y > -0.5 && y - m.y < 2) { inside |= 1 << n; if (v > fast) fast = v; } });
        const was = S[k + M.on];
        if (m.t === 'plate') S[k + M.on] = inside ? 1 : 0;
        else if (m.t === 'button') { if (inside & ~S[k + M.inside]) { S[k + M.timer] = Math.round(m.hold * HZ); S[k + M.last] = t + 1; this.emit('press', m.x, m.y, m.z, 1); } S[k + M.on] = S[k + M.timer] > 0 ? 1 : 0; }
        else { if (fast) S[k + M.info] = inside === S[k + M.inside] ? Math.max(S[k + M.info], fast) : fast; if (fast >= m.speed) { S[k + M.timer] = Math.round(m.hold * HZ); } S[k + M.on] = S[k + M.timer] > 0 ? 1 : 0; }
        S[k + M.inside] = inside; if (m.t !== 'button' && S[k + M.on] !== was) this.emit('press', m.x, m.y, m.z, S[k + M.on]);
        S[k + M.val] += clamp((m.t === 'plate' ? S[k + M.on] : inside ? 1 : 0) - S[k + M.val], -0.12, 0.12);
      } else if (m.t === 'sync') { const a = this.mech.findIndex(q => q.id === m.of[0]), b = this.mech.findIndex(q => q.id === m.of[1]), ta = S[OM + a * M.size + M.last], tb = S[OM + b * M.size + M.last]; if (ta && tb && Math.max(ta, tb) >= t && Math.abs(ta - tb) <= m.window * HZ) { S[k + M.timer] = m.hold * HZ; this.emit('press', m.x, 0, m.z, 1); } S[k + M.on] = S[k + M.timer] > 0 ? 1 : 0; }
      else {
        const go = this.met(m), sp = m.t === 'gate' ? 1 / (0.8 * HZ) : m.t === 'lift' ? 1.5 / (m.y1 - m.y0) / HZ : 1 / (2.2 * HZ), was = S[k + M.on]; S[k + M.on] = go ? 1 : 0; if (was !== S[k + M.on]) this.emit('move', m.x, 1, m.z, go ? 1 : 0); S[k + M.val] = clamp(S[k + M.val] + (go ? sp : -sp), 0, 1);
        // копия проехала там, где сейчас закрыто: петля противоречит сама себе
        const val = S[k + M.val]; if (!S[W.par]) for (let j = 0; j < this.ghosts.length; j++) { const g = this.ghosts[j], q = Math.min(t, g.n) * CH, x = g.d[q], y = g.d[q + 1], z = g.d[q + 2]; if (t >= g.n) continue; let bad = false; if (m.t === 'gate') bad = val < 0.35 && Math.abs(x - m.x) < m.w / 2 && Math.abs(z - m.z) < 0.9; else if (m.t === 'bridge') bad = val < 0.5 && x > m.x - 11 && x < m.x + 11 && Math.abs(z - m.z) < m.w / 2 && y > -1; else bad = Math.abs(x - m.x) < m.w / 2 && Math.abs(z - m.z) < m.d / 2 && y - (m.y0 + (m.y1 - m.y0) * val) > 1.6 && y - m.y1 < 1.6; if (bad) { S[W.par] = j + 1; S[W.parM] = i + 1; this.emit('paradox', x, y, z); } }
      }
    }
    this.syncMech();
  }
  syncMech() { // положение подвижных частей целиком выводится из S
    const S = this.S; for (let i = 0; i < this.mech.length; i++) { const m = this.mech[i], v = S[OM + i * M.size]; if (m.box) m.box.y1 = m.h * (1 - v) + 0.02; else if (m.t === 'lift') m.deck.y = lerp(m.y0, m.y1, v); else if (m.t === 'bridge') { const [ox] = this.level.origin, l = (m.x1 - m.x0) * v; m.deck.on = v > 0.02 ? 1 : 0; m.deck.hx = l / 2; m.deck.x = ox + m.x0 + l / 2; m.deck.hz = m.w / 2; m.deck.y = 0.17; } }
  }
  // ---------- краш-тест: разгон до заданной скорости и удар. Скорость всегда направлена к преграде (-Z), меняется только, чем повёрнута машина
  launch(kmh, what) {
    this.S.set(this.init); this.SI.set(this.initI); const v = kmh / 3.6, S = this.S, { x, z } = TEST, X = { offset: x + 55.8, pole: x + 85 }[what] ?? x, Z = { offset: z - 148.5, pole: z - 139.4, car: z - 120, roll: z - 60, drop: z - 60 }[what] ?? z - 163, L = this.spec.body, s = this.soft;
    const yaw = { side: Math.PI / 2, rear: 0, corner: Math.PI - 0.62, roll: Math.PI / 2 }[what] ?? Math.PI, half = what === 'side' || what === 'roll' ? L.W / 2 : L.L / 2, near = what === 'side' || what === 'rear' || what === 'corner' ? 0.12 : 1.1; this.place(X, Z + Math.max(near < 1 ? 2.5 : 20, v * near) + half, yaw, yaw === Math.PI ? v : 0);
    if (yaw !== Math.PI) { for (let i = 0; i < s.n; i++) s.v[i * 3 + 2] = -v; if (what === 'rear') s.om.fill(-v / this.spec.R); }
    // переворот: машина летит боком и уже вращается вокруг продольной оси; падение: носом вниз с высоты v²/2g
    if (what === 'roll' || what === 'drop') { const a = what === 'roll' ? -0.5 : -0.45, c = Math.cos(a), n = Math.sin(a), w = what === 'roll' ? -v * 0.45 : 0, h = what === 'roll' ? 0.75 : Math.min(3, v * v / 19.62), vy = what === 'drop' ? -Math.sqrt(Math.max(0, v * v - 19.62 * h)) : 0; for (let i = 0; i < s.n * 3; i += 3) { const y = s.p[i + 1] - S[OC + 1], d = s.p[i + 2] - S[OC + 2], Y = y * c - d * n, D = y * n + d * c; s.p[i + 1] = S[OC + 1] + Y + h; s.p[i + 2] = S[OC + 2] + D; s.v[i + 1] = -w * D + vy; s.v[i + 2] = (what === 'roll' ? -v : 0) + w * Y; } s.om.fill(0); }
    if (yaw !== Math.PI || what === 'drop') this.assess(); S[W.test] = 1; for (let i = 0; i < 16; i++) S[OB + i * B.size] = 0;
    if (what === 'car') { const t = OT + NT * T.size; S[t] = 3; S[t + T.type] = 0; S[t + T.e] = -1; S[t + T.x] = x; S[t + T.y] = 0; S[t + T.z] = Z - 2.4; S[t + T.yaw] = Math.PI / 2; S[t + T.key] = -1; S[t + T.hue] = 0.4; }
    this.head = 0; this.ev.length = 0; this.snap();
  }
}
