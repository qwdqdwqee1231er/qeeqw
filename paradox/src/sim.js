// Симуляция без графики. Всё изменяемое состояние мира лежит в одном Float64Array S и одном Int16Array SI,
// поэтому снимок мира это копия двух массивов, а перемотка: снимок + точный пересчёт не более 14 тиков по журналу ввода.
import { clamp, lerp, wrapPi, rngNext, makeRng } from './util.js';
import { CARS, TRAFFIC } from './cars.js';
import { City, makeNear, ground, GR, SURF, A, WET, GRASS, nodes, edges, adj, signal, edgeY, astar, edgeBetween, line, cellOf, N } from './city.js';
import { LEVELS } from './levels.js';

export const HZ = 60, DT = 1 / HZ, LOOP = 45 * HZ, SNAP = 15, SNAPS = 184, RING = 4096;
export const W = { tick: 0, rng: 1, done: 2, par: 3, parM: 4, sunk: 5, debris: 6, test: 7, size: 10 };
export const C = { p: 0, q: 3, v: 7, w: 10, comp: 13, om: 17, ang: 21, steer: 25, gear: 26, rpm: 27, shift: 28, thr: 29, brk: 30, hb: 31, slip: 32, eng: 36, susp: 37, parts: 41, crush: 42, nd: 46, peak: 47, hitT: 48, hitV: 49, surf: 50, load: 54, vmax: 58, air: 59, def: 64, size: 256 };
export const T = { on: 0, type: 1, e: 2, dir: 3, s: 4, d: 5, dT: 6, v: 7, ri: 8, rn: 9, conn: 10, x: 11, y: 12, z: 13, yaw: 14, vx: 15, vz: 16, wy: 17, stuck: 18, crush: 19, key: 23, hue: 24, blink: 25, brake: 26, ang: 27, size: 28 };
export const B = { type: 0, x: 1, y: 2, z: 3, vx: 4, vy: 5, vz: 6, yaw: 7, pitch: 8, roll: 9, wy: 10, wp: 11, wr: 12, sleep: 13, size: 14 };
export const M = { val: 0, on: 1, timer: 2, last: 3, info: 4, inside: 5, size: 6 };
export const NT = 48, NP = 8, NB = 48, DEBRIS = 32, NM = 12, ROUTE = 40, CH = 24, MAXGHOST = 4, NDEF = 24;
export const OC = W.size, OT = OC + C.size, OB = OT + (NT + NP) * T.size, OM = OB + NB * B.size, SIZE = OM + NM * M.size;
const BLK = NT * ROUTE, SISIZE = BLK + edges.length;
export const FREE_START = [line(8) - 5.25, line(6) + 40, 0], TEST = { x: 750, z: -750 };
const G0 = 9.81, CLIMB = 0.28, BODY = { 1: [0.18, 0.35, 4], 2: [0.32, 0.45, 25], 3: [0.42, 0.42, 14] };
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
  constructor() {
    this.city = new City(); this.S = new Float64Array(SIZE); this.SI = new Int16Array(SISIZE); this.init = new Float64Array(SIZE); this.initI = new Int16Array(SISIZE);
    this.snaps = Array.from({ length: SNAPS }, () => new Float64Array(SIZE)); this.snapsI = Array.from({ length: SNAPS }, () => new Int16Array(SISIZE));
    this.log = new Uint8Array(RING * 4);
    this.pool = Array.from({ length: MAXGHOST + 1 }, () => ({ d: new Float32Array((LOOP + 1) * CH), n: 0, def: new Float64Array(NDEF * 8), nd: 0, car: 0 }));
    this.ghosts = []; this.cur = this.pool.pop(); this.near = makeNear(); this.nearB = makeNear(); this.near.dyn = []; this.ev = []; this.mute = false; this.head = 0;
    this.a = obb(); this.b = obb(); this.in = { steer: 0, thr: 0, brk: 0, hb: false, assist: true };
    this.blkTmp = new Uint8Array(edges.length); this.routeTmp = new Int16Array(ROUTE); this.tc = new Float64Array((NT + NP) * 2); this.pv = new Float64Array(3);
  }
  get tick() { return this.S[0]; }
  get speed() { const S = this.S, v = OC + C.v; return Math.hypot(S[v], S[v + 1], S[v + 2]); }
  fwd() { const S = this.S, q = OC + C.q, x = S[q], y = S[q + 1], z = S[q + 2], w = S[q + 3]; return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]; }

  start({ mode, level = 0, car = 0, seed = 7, wet = 0 }) {
    this.mode = mode; this.level = mode === 'level' ? LEVELS.find(l => l.id === level) : null; this.car = car; this.spec = CARS[car]; this.wet = this.level ? this.level.wet : wet; this.seed = seed;
    this.city.setArena(this.level ? this.level.id : 0);
    while (this.ghosts.length) this.pool.push(this.ghosts.pop());
    const s = this.spec, wb = s.wf - s.wr, I = s.body;
    this.c0 = [0, 1, 2, 3].map(i => s.mass * G0 * (i < 2 ? -s.wr : s.wf) / wb / 2 / s.k); this.N0 = this.c0.map(c => c * s.k);
    this.Ix = s.mass / 12 * (I.L * I.L + I.H * I.H); this.Iy = s.mass / 12 * (I.L * I.L + I.W * I.W); this.Iz = s.mass / 12 * (I.W * I.W + I.H * I.H) * 1.15;
    this.mech = this.level ? this.level.mech.map(m => { const [ox, oz] = this.level.origin; const o = { ...m, x: ox + (m.x ?? (m.x0 + m.x1) / 2), z: oz + m.z }; o.box = m.t === 'gate' ? { x: o.x, z: o.z, hx: m.w / 2, hz: m.d / 2, c: 1, s: 0, y0: -1, y1: m.h, r: Math.hypot(m.w, m.d) / 2, gate: 1 } : null; o.y = this.level.plateY?.[m.id] ?? 0; return o; }) : [];
    this.near.dyn = this.mech.filter(m => m.t === 'lift' || m.t === 'bridge').map(m => m.deck = { x: m.x, z: m.z, hx: (m.w || 0) / 2, hz: (m.d || m.w) / 2, y: 0.15, on: 1 });
    this.nearB.dyn = this.near.dyn;
    this.S.fill(0); this.SI.fill(0); this.S[W.rng] = seed * 7919 + (this.level ? this.level.id : 0) * 131;
    const p = this.level ? [this.level.origin[0] + this.level.start[0], this.level.origin[1] + this.level.start[1], this.level.start[2]] : mode === 'crash' ? [TEST.x, TEST.z - 40, Math.PI] : FREE_START;
    this.place(p[0], p[1], p[2]); this.spawnProps(p); if (mode !== 'crash') for (let i = 0; i < NT; i++) this.spawnTraffic(i, true);
    this.syncMech(); this.init.set(this.S); this.initI.set(this.SI); this.reset();
  }
  place(x, z, yaw, v = 0) {
    const S = this.S, o = OC; S.fill(0, o, o + C.size); this.city.gather(x, z, 6, this.near); ground(x, z, 3, this.near);
    S[o] = x; S[o + 1] = GR.y + this.spec.cg; S[o + 2] = z; S[o + C.q + 1] = Math.sin(yaw / 2); S[o + C.q + 3] = Math.cos(yaw / 2); S[o + C.gear] = 1; S[o + C.rpm] = this.spec.idle; S[o + C.hitT] = -999;
    for (let i = 0; i < 4; i++) { S[o + C.comp + i] = this.c0[i]; S[o + C.load + i] = this.N0[i]; S[o + C.om + i] = v / this.spec.R; }
    S[o + C.v] = Math.sin(yaw) * v; S[o + C.v + 2] = Math.cos(yaw) * v;
    if (v) { let g = 1; while (g < 6 && v / this.spec.R * this.spec.gears[g - 1] * this.spec.final * 9.549 > this.spec.redline * 0.8) g++; S[o + C.gear] = g; }
  }
  reset() { // новая попытка: то же начальное состояние, копии остаются
    this.S.set(this.init); this.SI.set(this.initI); this.head = 0; this.cur.n = 0; this.cur.nd = 0; this.cur.car = this.car; this.ev.length = 0; this.syncMech(); this.record(); this.snap();
  }
  commit() { // текущая попытка становится копией
    if (this.ghosts.length >= (this.level?.copies ?? 0)) return false;
    const c = this.cur, S = this.S; c.n = Math.min(this.tick, LOOP); c.nd = S[OC + C.nd]; for (let i = 0; i < NDEF * 8; i++) c.def[i] = S[OC + C.def + i];
    this.ghosts.push(c); this.cur = this.pool.pop(); this.reset(); return true;
  }
  dropGhost() { const g = this.ghosts.pop(); if (g) { this.pool.push(g); this.reset(); } return !!g; }
  record() {
    if (this.mode !== 'level') return; const S = this.S, t = this.tick; if (t > LOOP) return; const d = this.cur.d, k = t * CH, o = OC, f = this.fwd();
    for (let i = 0; i < 7; i++) d[k + i] = S[o + i];
    d[k + 7] = S[o + C.v] * f[0] + S[o + C.v + 1] * f[1] + S[o + C.v + 2] * f[2]; d[k + 8] = S[o + C.steer]; for (let i = 0; i < 4; i++) d[k + 9 + i] = S[o + C.comp + i];
    d[k + 13] = S[o + C.ang] % 6283.185307; d[k + 14] = S[o + C.ang + 2] % 6283.185307; d[k + 15] = (S[o + C.brk] > 0.05 ? 1 : 0) | (S[o + C.hb] ? 2 : 0) | (S[o + C.gear] < 0 ? 4 : 0); d[k + 16] = S[o + C.rpm]; d[k + 17] = S[o + C.parts];
    for (let i = 0; i < 4; i++) d[k + 18 + i] = S[o + C.crush + i]; d[k + 22] = S[o + C.eng]; d[k + 23] = Math.max(S[o + C.slip], S[o + C.slip + 1], S[o + C.slip + 2], S[o + C.slip + 3]); this.cur.n = t;
  }
  snap() { const k = (this.tick / SNAP) % SNAPS; this.snaps[k].set(this.S); this.snapsI[k].set(this.SI); }
  get tail() { return Math.max(0, this.head - LOOP); }
  // ---------- время
  step(inp) {
    const t = this.tick, k = (t % RING) * 4, L = this.log;
    L[k] = Math.round(clamp(inp.steer, -1, 1) * 127) + 128; L[k + 1] = Math.round(clamp(inp.thr, 0, 1) * 255); L[k + 2] = Math.round(clamp(inp.brk, 0, 1) * 255); L[k + 3] = (inp.hb ? 1 : 0) | (inp.assist === false ? 0 : 2);
    this.advance(); this.head = this.S[0]; if (this.head % SNAP === 0) this.snap(); // новое действие стирает всё, что было записано дальше
  }
  seek(t) { // точное восстановление мира на момент t
    t = clamp(Math.round(t), this.tail, this.head); const b = Math.floor(t / SNAP) * SNAP, k = (b / SNAP) % SNAPS;
    this.S.set(this.snaps[k]); this.SI.set(this.snapsI[k]); this.syncMech(); this.mute = true;
    while (this.S[0] < t) this.advance();
    this.mute = false; this.ev.length = 0; return this.tick;
  }
  emit(type, x, y, z, a, b) { if (!this.mute && this.ev.length < 64) this.ev.push({ type, x, y, z, a, b }); }
  rnd() { this.S[W.rng] = rngNext(this.S[W.rng]); return rngNext.v; }
  advance() {
    const S = this.S, k = (S[0] % RING) * 4, L = this.log, I = this.in, o = OC;
    I.steer = (L[k] - 128) / 127; I.thr = L[k + 1] / 255; I.brk = L[k + 2] / 255; I.hb = !!(L[k + 3] & 1); I.assist = !!(L[k + 3] & 2);
    const vx = S[o + C.v], vy = S[o + C.v + 1], vz = S[o + C.v + 2];
    this.stepMech(); this.city.gather(S[o], S[o + 2], 7, this.near); for (const m of this.mech) if (m.box && m.box.y1 > 0.05) this.near.boxes.push(m.box);
    this.carSub(DT / 2); this.carSub(DT / 2); this.carHits();
    this.stepTraffic(); this.stepBodies();
    const g = Math.hypot(S[o + C.v] - vx, S[o + C.v + 1] - vy, S[o + C.v + 2] - vz) / DT / G0; if (g > S[o + C.peak]) S[o + C.peak] = g;
    const sp = this.speed; if (sp > S[o + C.vmax]) S[o + C.vmax] = sp;
    if (S[o + 1] < -3 && this.near.dyn && !(S[W.sunk])) { let deep = false; for (const c of this.near.chunks) for (const q of (c.main ? this.city.chunk(...c.main) : c).cuts) if (q[4] === -6 && S[o] > q[0] && S[o] < q[1] && S[o + 2] > q[2] && S[o + 2] < q[3]) deep = true; if (deep) { S[W.sunk] = 1; this.emit('sunk', S[o], S[o + 1], S[o + 2]); } }
    if (this.level && !S[W.done] && !S[W.par] && !S[W.sunk]) { const [ox, oz] = this.level.origin, [fx, fz] = this.level.finish; if (Math.abs(S[o] - ox - fx) < 4.6 && Math.abs(S[o + 2] - oz - fz) < 4.6) { S[W.done] = S[0] + 1; this.emit('finish'); } }
    S[0]++; this.record();
  }

  // ---------- автомобиль игрока: один подшаг 1/120 с
  carSub(dt) {
    const S = this.S, o = OC, sp = this.spec, I = this.in, near = this.near, m = sp.mass, cg = sp.cg;
    let x = S[o + 3], y = S[o + 4], z = S[o + 5], w = S[o + 6];
    const Xx = 1 - 2 * (y * y + z * z), Xy = 2 * (x * y + w * z), Xz = 2 * (x * z - w * y), Yx = 2 * (x * y - w * z), Yy = 1 - 2 * (x * x + z * z), Yz = 2 * (y * z + w * x), Zx = 2 * (x * z + w * y), Zy = 2 * (y * z - w * x), Zz = 1 - 2 * (x * x + y * y);
    let vx = S[o + 7], vy = S[o + 8], vz = S[o + 9], wx = S[o + 10], wy = S[o + 11], wz = S[o + 12];
    const lonV = vx * Zx + vy * Zy + vz * Zz, latV = vx * Xx + vy * Xy + vz * Xz, spd = Math.hypot(vx, vy, vz);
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
    // двигатель и автомат
    const dF = sp.drive[0], dR = sp.drive[1], omD = (dF * (S[o + C.om] + S[o + C.om + 1]) + dR * (S[o + C.om + 2] + S[o + C.om + 3])) / 2;
    const ratio = (gear < 0 ? -sp.rev : sp.gears[gear - 1]) * sp.final, rw = Math.abs(omD * ratio) * 9.549, slipLaunch = sp.idle + thr * sp.redline * 0.42;
    const rpmT = clamp(Math.max(rw, gear === 1 || gear < 0 ? slipLaunch : sp.idle), dead ? 0 : sp.idle, sp.redline * 1.04); S[o + C.rpm] += (rpmT - S[o + C.rpm]) * Math.min(1, dt * 22);
    if (S[o + C.shift] > 0) S[o + C.shift] -= dt;
    else if (gear > 0) {
      const g = lonV / sp.R * sp.gears[gear - 1] * sp.final * 9.549, up = sp.redline * lerp(0.5, 0.94, thr);
      if (gear < 6 && g > up) { gear++; S[o + C.shift] = 0.16; this.emit('shift', 0, 0, 0, 1); }
      else if (gear > 1 && lonV / sp.R * sp.gears[gear - 2] * sp.final * 9.549 < sp.redline * lerp(0.34, 0.68, thr)) { gear--; S[o + C.shift] = 0.1; }
    }
    S[o + C.gear] = gear;
    const u = S[o + C.rpm] / sp.redline, curve = u > 1 ? 0 : clamp(1.02 - 1.5 * (u - 0.62) * (u - 0.62), 0.3, 1), health = dead ? 0 : 1 - 0.7 * S[o + C.eng];
    let Te = sp.torque * curve * thr * health; if (thr < 0.05 && rw > sp.idle * 1.3) Te = -sp.torque * 0.16 * u; if (S[o + C.shift] > 0) Te *= 0.1;
    const Tw = Te * ratio * 0.9;
    // силы
    const drag = 0.6 * sp.cda * spd, down = 0.6 * sp.cl * lonV * lonV; let Fx = -drag * vx - Yx * down, Fy = -m * G0 - drag * vy - Yy * down, Fz = -drag * vz - Yz * down, Tx = 0, Ty = 0, Tz = 0, contacts = 0;
    const parts = S[o + C.parts];
    for (let i = 0; i < 4; i++) {
      const lx = i & 1 ? -sp.tw : sp.tw, lz = i < 2 ? sp.wf : sp.wr, c0 = this.c0[i], dmg = S[o + C.susp + i], lost = parts & (256 << i);
      if (lost) { S[o + C.load + i] = 0; S[o + C.slip + i] = 0; S[o + C.comp + i] = 0; continue; }
      const ly = -cg - c0; let rx = Xx * lx + Yx * ly + Zx * lz, ry = Xy * lx + Yy * ly + Zy * lz, rz = Xz * lx + Yz * ly + Zz * lz;
      const px = S[o] + rx, py = S[o + 1] + ry, pz = S[o + 2] + rz; ground(px, pz, py + c0 + CLIMB, near);
      const ds = i < 2 ? steer + (i & 1 ? 1 : -1) * dmg * 0.05 : 0, front = i < 2, share = (front ? dF : dR) / 2;
      let comp = Yy > 0.25 ? (GR.y - py) / Math.max(Yy, 0.4) : 0; const Iw = 1.3 + Math.abs(ratio) * Math.abs(ratio) * 0.1 * share;
      let Tb = brk * sp.brake * (front ? 0.31 : 0.19) + (!front && I.hb ? 3400 : 0); if (thr < 0.02 && brk < 0.02 && Math.abs(lonV) < 0.6) Tb = 900;
      let om = S[o + C.om + i];
      if (comp <= 0) { om += Tw * share / Iw * dt; const b = Tb / Iw * dt; om = Math.abs(om) < b ? 0 : om - Math.sign(om) * b; om = clamp(om, -330, 330); S[o + C.om + i] = om; S[o + C.ang + i] += om * dt; S[o + C.comp + i] = 0; S[o + C.load + i] = 0; S[o + C.slip + i] = 0; continue; }
      contacts++; const max = c0 + 0.12; comp = Math.min(comp, max + 0.12);
      rx += Yx * comp; ry += Yy * comp; rz += Yz * comp;
      const nx = GR.nx, ny = GR.ny, nz = GR.nz, cvx = vx + wy * rz - wz * ry, cvy = vy + wz * rx - wx * rz, cvz = vz + wx * ry - wy * rx, vn = cvx * nx + cvy * ny + cvz * nz;
      const other = S[o + C.comp + (i ^ 1)], k = sp.k * (1 - 0.45 * dmg);
      let Nf = k * comp - sp.c * (1 - 0.6 * dmg) * vn + sp.arb * (comp - other) + (comp > max ? (comp - max) * sp.k * 6 : 0); Nf = clamp(Nf, 0, this.N0[i] * 9); S[o + C.comp + i] = comp; S[o + C.load + i] = Nf;
      // шина
      const cs = Math.cos(ds), sn = Math.sin(ds); let fx = Zx * cs + Xx * sn, fy = Zy * cs + Xy * sn, fz = Zz * cs + Xz * sn; const fn = fx * nx + fy * ny + fz * nz; fx -= fn * nx; fy -= fn * ny; fz -= fn * nz; const fl = 1 / Math.max(1e-6, Math.hypot(fx, fy, fz)); fx *= fl; fy *= fl; fz *= fl;
      const sx = ny * fz - nz * fy, sy = nz * fx - nx * fz, sz = nx * fy - ny * fx, a = cvx * fx + cvy * fy + cvz * fz, b = cvx * sx + cvy * sy + cvz * sz;
      const su = SURF[GR.s], loose = GR.s === GRASS || GR.s === 2; let mu = su.mu; if (GR.s === A || GR.s === 4) mu = lerp(mu, SURF[WET].mu, this.wet); else if (GR.s === GRASS) mu = lerp(mu, 0.42, this.wet);
      mu *= (loose ? 1 + (sp.id === 'rubezh' ? 0.22 : 0) : sp.grip) * (1 - 0.35 * dmg) * clamp(1.08 - 0.08 * Nf / this.N0[i], 0.72, 1.08); S[o + C.surf + i] = GR.s === A && this.wet > 0.4 ? WET : GR.s;
      const kp = loose ? 0.22 : 0.1, ap = loose ? 0.24 : 0.15, den = Math.max(Math.abs(a), 3), kap = (om * sp.R - a) / den, tan = b / den;
      if (I.assist) { if (brk > 0 && kap < -0.13 && Math.abs(a) > 4 && gear > 0) Tb *= (!front && I.hb) ? 1 : 0.15; }
      let drv = Tw * share; if (I.assist && gear > 0 && kap > (sp.drive[0] === 0 ? 0.28 : 0.16)) drv *= 0.25;
      const r1 = kap / kp, r2 = tan / ap, rho = Math.hypot(r1, r2), f = mu * Nf * (rho < 1e-6 ? 2 : (rho < 1 ? rho * (2 - rho) : Math.max(loose ? 0.95 : 0.8, 1 - (rho - 1) * 0.05)) / rho);
      const K = f / (kp * den), D = Iw + dt * K * sp.R * sp.R; om = (Iw * om + dt * (drv + K * sp.R * a)) / D; const bk = Tb * dt / D; om = Math.abs(om) < bk ? 0 : om - Math.sign(om) * bk;
      const roll = -clamp(a * 4, -1, 1) * su.roll * Nf, Fl = clamp(K * (om * sp.R - a), -mu * Nf, mu * Nf) + roll, Fs = -f * r2;
      S[o + C.om + i] = om; S[o + C.ang + i] += om * dt; S[o + C.slip + i] = Math.max(0, rho - 0.9) * Math.min(1, Math.hypot(om * sp.R - a, b) / 5);
      const gx = nx * Nf + fx * Fl + sx * Fs, gy = ny * Nf + fy * Fl + sy * Fs, gz = nz * Nf + fz * Fl + sz * Fs;
      Fx += gx; Fy += gy; Fz += gz; Tx += ry * gz - rz * gy; Ty += rz * gx - rx * gz; Tz += rx * gy - ry * gx;
    }
    if (dR) { const q = o + C.om + 2, e = (S[q] - S[q + 1]) * 0.06; S[q] -= e; S[q + 1] += e; } if (dF) { const q = o + C.om, e = (S[q] - S[q + 1]) * 0.04; S[q] -= e; S[q + 1] += e; }
    S[o + C.air] = contacts ? 0 : S[o + C.air] + dt;
    // днище и крыша о землю
    const bd = sp.body, hF = bd.L / 2 - S[o + C.crush], hB = bd.L / 2 - S[o + C.crush + 1];
    for (let i = 0; i < 8; i++) {
      const top = i > 3, lx = (i & 1 ? -1 : 1) * bd.W / 2 * (top ? bd.roofW + 0.1 : 0.94), ly = top ? bd.H - cg - 0.04 : bd.bot - cg, lz = top ? (i & 2 ? -bd.L * 0.22 : bd.L * 0.08) : (i & 2 ? -hB + 0.1 : hF - 0.1);
      const rx = Xx * lx + Yx * ly + Zx * lz, ry = Xy * lx + Yy * ly + Zy * lz, rz = Xz * lx + Yz * ly + Zz * lz, py = S[o + 1] + ry; if (top && Yy > 0.75) break;
      ground(S[o] + rx, S[o + 2] + rz, py + 0.4, near); const pen = GR.y - py; if (pen <= 0) continue;
      const ax = vx + wy * rz - wz * ry, ay = vy + wz * rx - wx * rz, az = vz + wx * ry - wy * rx, vn = ax * GR.nx + ay * GR.ny + az * GR.nz, n = clamp(m * (110 * pen - 7 * vn), 0, m * 70), tx = ax - vn * GR.nx, ty = ay - vn * GR.ny, tz = az - vn * GR.nz, tv = Math.hypot(tx, ty, tz), fr = n * 0.42 / Math.max(tv, 0.6);
      const gx = GR.nx * n - tx * fr, gy = GR.ny * n - ty * fr, gz = GR.nz * n - tz * fr; Fx += gx; Fy += gy; Fz += gz; Tx += ry * gz - rz * gy; Ty += rz * gx - rx * gz; Tz += rx * gy - ry * gx;
      if (tv > 4 && n > m * 1.5) this.emit('spark', S[o] + rx, GR.y + 0.03, S[o + 2] + rz, tv, 0.4);
    }
    vx += Fx / m * dt; vy += Fy / m * dt; vz += Fz / m * dt;
    const ax = (Tx * Xx + Ty * Xy + Tz * Xz) / this.Ix, ay = (Tx * Yx + Ty * Yy + Tz * Yz) / this.Iy, az = (Tx * Zx + Ty * Zy + Tz * Zz) / this.Iz, damp = 1 - 0.25 * dt;
    wx = (wx + (Xx * ax + Yx * ay + Zx * az) * dt) * damp; wy = (wy + (Xy * ax + Yy * ay + Zy * az) * dt) * damp; wz = (wz + (Xz * ax + Yz * ay + Zz * az) * dt) * damp;
    const wl = Math.hypot(wx, wy, wz); if (wl > 14) { wx *= 14 / wl; wy *= 14 / wl; wz *= 14 / wl; }
    S[o] += vx * dt; S[o + 1] += vy * dt; S[o + 2] += vz * dt; S[o + 7] = vx; S[o + 8] = vy; S[o + 9] = vz; S[o + 10] = wx; S[o + 11] = wy; S[o + 12] = wz;
    const h = dt / 2, nx = x + h * (wx * w + wy * z - wz * y), ny = y + h * (wy * w + wz * x - wx * z), nz = z + h * (wz * w + wx * y - wy * x), nw = w - h * (wx * x + wy * y + wz * z), l = 1 / Math.hypot(nx, ny, nz, nw);
    S[o + 3] = nx * l; S[o + 4] = ny * l; S[o + 5] = nz * l; S[o + 6] = nw * l;
    this.staticHits(dt);
  }
  carBox(b) { // прямоугольник кузова с учётом смятия
    const S = this.S, o = OC, bd = this.spec.body, f = this.fwd(), l = Math.max(0.05, Math.hypot(f[0], f[2])), s = f[0] / l, c = f[2] / l, k = o + C.crush, dz = (S[k + 1] - S[k]) / 2, dx = (S[k + 3] - S[k + 2]) / 2;
    b.c = c; b.s = s; b.hz = (bd.L - S[k] - S[k + 1]) / 2 * Math.max(0.45, l); b.hx = (bd.W - S[k + 2] - S[k + 3]) / 2; b.x = S[o] + dx * c + dz * s; b.z = S[o + 2] - dx * s + dz * c; return b;
  }
  staticHits(dt) {
    const S = this.S, o = OC, low = S[o + 1] - this.spec.cg + CLIMB, high = S[o + 1] - this.spec.cg + this.spec.body.H, a = this.carBox(this.a);
    for (const b of this.near.boxes) {
      if (b.y1 <= low || b.y0 >= high) continue; const dx = b.x - a.x, dz = b.z - a.z, r = b.r + 3.2; if (dx * dx + dz * dz > r * r) continue;
      if (b.pk && this.woken(b.pk)) continue;
      if (!sat(a, b)) continue;
      if (b.pk) { this.wake(b); continue; }
      this.impact(dt, null, b.hx < 0.7 && b.hz < 0.7 ? 0.55 : 1); this.carBox(a);
    }
  }
  // удар в точке HIT. k: индекс машины потока или null для неподвижной преграды
  impact(dt, k, soft) {
    const S = this.S, o = OC, sp = this.spec, m = sp.mass, rx = HIT.px - S[o], rz = HIT.pz - S[o + 2], ry = -0.1, nx = HIT.nx, nz = HIT.nz; let ox = 0, oz = 0, im2 = 0, qx = 0, qz = 0, I2 = 1, t = 0, tp = null;
    if (k !== null) { t = OT + k * T.size; tp = TRAFFIC[S[t + T.type]]; qx = HIT.px - S[t + T.x]; qz = HIT.pz - S[t + T.z]; ox = S[t + T.vx] + S[t + T.wy] * qz; oz = S[t + T.vz] - S[t + T.wy] * qx; I2 = tp.mass / 3 * (tp.hl * tp.hl + tp.hw * tp.hw); const c = qz * nx - qx * nz; im2 = 1 / tp.mass + c * c / I2; }
    const wy = S[o + 11], rvx = S[o + 7] + wy * rz - S[o + 12] * ry - ox, rvz = S[o + 9] + S[o + 10] * ry - wy * rx - oz, vn = rvx * nx + rvz * nz, rc = rz * nx - rx * nz, meff = 1 / (1 / m + rc * rc / this.Iy + im2);
    let push = HIT.pen, J = 0; const shareA = k === null ? 1 : tp.mass / (tp.mass + m);
    const f = this.fwd(), fl = Math.max(0.05, Math.hypot(f[0], f[2])), s = f[0] / fl, c = f[2] / fl, nl = nx * c - nz * s, nf = nx * s + nz * c, zone = Math.abs(nf) >= Math.abs(nl) ? (nf < 0 ? 0 : 1) : (nl < 0 ? 2 : 3), side = zone > 1;
    if (vn < 0) {
      const v = -vn; J = v * meff; const ck = o + C.crush + zone, cm = side ? 0.34 : zone ? 0.8 : Math.min(1.15, sp.body.L / 2 - sp.body.ws[0] - 0.05);
      if (v > 2.2 && S[ck] < cm) {
        const F = (250e3 + 1400e3 * S[ck]) * soft * (side ? 0.8 : 1) * m / 1380; J = Math.min(J, F * dt);
        const d = Math.min(push * (k === null ? 1 : 0.5), cm - S[ck]); S[ck] += d; push -= d;
        if (k !== null) { const yw = S[t + T.yaw], a = nx * Math.sin(yw) + nz * Math.cos(yw), b = nx * Math.cos(yw) - nz * Math.sin(yw), z2 = Math.abs(a) > Math.abs(b) ? (a > 0 ? 0 : 1) : (b > 0 ? 2 : 3), q = t + T.crush + z2, d2 = Math.min(d, (z2 > 1 ? 0.3 : 0.8) - S[q]); if (d2 > 0) { S[q] += d2; push = Math.max(0, push - d2); } }
        const lx = rx * c - rz * s, lz = rx * s + rz * c; this.damage(zone, d, v, clamp(lx, -sp.body.W / 2, sp.body.W / 2), lz, nl, nf, soft < 1 ? 0.45 : 0.95);
      } else J *= 1.12;
      const tx = -nz, tz = nx, vt = rvx * tx + rvz * tz, rt = rz * tx - rx * tz, mt = 1 / (1 / m + rt * rt / this.Iy + (k === null ? 0 : 1 / tp.mass)), Jt = clamp(-vt * mt, -0.32 * J, 0.32 * J), jx = nx * J + tx * Jt, jz = nz * J + tz * Jt;
      S[o + 7] += jx / m; S[o + 9] += jz / m; S[o + 11] += (rz * jx - rx * jz) / this.Iy;
      const px = ry * jz, pz = -ry * jx; S[o + 10] += px / this.Ix * 0.6; S[o + 12] += pz / this.Iz * 0.4;
      if (k !== null) { S[t + T.vx] -= jx / tp.mass; S[t + T.vz] -= jz / tp.mass; S[t + T.wy] -= (qz * jx - qx * jz) / I2; }
      if (v > 1.2) { this.emit('hit', HIT.px, S[o + 1], HIT.pz, v, J / 1000); if (S[0] - S[o + C.hitT] > 20 || v > S[o + C.hitV]) S[o + C.hitV] = v; S[o + C.hitT] = S[0]; }
      else if (Math.abs(vt) > 3) this.emit('spark', HIT.px, S[o + 1] + 0.1, HIT.pz, Math.abs(vt), 0.5);
    }
    S[o] += nx * push * shareA; S[o + 2] += nz * push * shareA; if (k !== null) { S[t + T.x] -= nx * push * (1 - shareA); S[t + T.z] -= nz * push * (1 - shareA); }
  }
  damage(zone, d, v, lx, lz, nl, nf, rad) {
    const S = this.S, o = OC, bd = this.spec.body, q = o + C.def; if (zone === 0) lz = bd.L / 2; else if (zone === 1) lz = -bd.L / 2; else lx = (zone === 2 ? 1 : -1) * bd.W / 2;
    let n = S[o + C.nd], e = -1, bestD = 1e9; for (let i = 0; i < n; i++) { const a = q + i * 8, dd = Math.hypot(S[a] - lx, S[a + 2] - lz) + (S[a + 3] * nl + S[a + 4] * nf < 0.7 ? 3 : 0); if (dd < bestD) { bestD = dd; e = a; } }
    if (n < NDEF && (e < 0 || bestD > 0.5)) { e = q + n * 8; S[o + C.nd] = n + 1; S[e] = lx; S[e + 1] = zone > 1 ? 0.15 : 0.05; S[e + 2] = lz; S[e + 3] = nl; S[e + 4] = nf; S[e + 5] = 0; S[e + 6] = rad; S[e + 7] = S[0]; } if (e >= 0) S[e + 5] += d;
    const cr = o + C.crush, off = part => { if (!(S[o + C.parts] & (1 << part))) { S[o + C.parts] |= 1 << part; this.throwPart(part, nl, nf, v); } };
    if (zone === 0) { S[o + C.eng] = Math.min(1, S[o + C.eng] + d * 0.9); if (S[cr] > 0.17) off(0); if (S[cr] > 0.52) off(2); for (let i = 0; i < 2; i++) S[o + C.susp + i] += d * (lx * (i ? -1 : 1) > -0.25 ? 0.85 : 0.35) * (Math.abs(lx) > 0.35 ? 1.5 : 0.9); }
    else if (zone === 1) { if (S[cr + 1] > 0.17) off(1); if (S[cr + 1] > 0.5) off(3); for (let i = 2; i < 4; i++) S[o + C.susp + i] += d * (lx * (i & 1 ? -1 : 1) > -0.25 ? 0.8 : 0.3); }
    else { const r = zone - 2; if (v > 3.5) off(6 + r); if (S[cr + zone] > 0.17 && Math.abs(lz) < 1.4) off(4 + r); for (const i of [r, r + 2]) if (Math.abs(lz - (i < 2 ? this.spec.wf : this.spec.wr)) < 0.75) S[o + C.susp + i] += d * 3.4; }
    for (let i = 0; i < 4; i++) if (S[o + C.susp + i] >= 1) { S[o + C.susp + i] = 1; off(8 + i); }
  }
  throwPart(part, nl, nf, v) { // оторванная деталь становится самостоятельным телом
    const S = this.S, o = OC, bd = this.spec.body, sp = this.spec, f = this.fwd(), s = f[0], c = f[2], i = DEBRIS + S[W.debris]++ % (NB - DEBRIS), b = OB + i * B.size;
    const pos = [[0, -0.1, bd.L / 2], [0, 0, -bd.L / 2], [0, 0.35, bd.L * 0.3], [0, 0.35, -bd.L * 0.4], [bd.W / 2, 0.1, 0], [-bd.W / 2, 0.1, 0], [bd.W / 2, 0.45, 0.6], [-bd.W / 2, 0.45, 0.6], [sp.tw, -0.2, sp.wf], [-sp.tw, -0.2, sp.wf], [sp.tw, -0.2, sp.wr], [-sp.tw, -0.2, sp.wr]][part], sx = pos[0] ? Math.sign(pos[0]) : this.rnd() * 2 - 1, k = Math.min(v, 22);
    S[b] = 10 + part; S[b + 1] = S[o] + pos[0] * c + pos[2] * s; S[b + 2] = S[o + 1] + pos[1]; S[b + 3] = S[o + 2] - pos[0] * s + pos[2] * c;
    const ox = sx * (1.5 + this.rnd() * 0.16 * k), oz = -nf * k * 0.12; S[b + 4] = S[o + 7] * 0.55 + ox * c + oz * s; S[b + 5] = 1.8 + k * (0.1 + this.rnd() * 0.14); S[b + 6] = S[o + 9] * 0.55 - ox * s + oz * c;
    S[b + 7] = Math.atan2(s, c); S[b + 8] = 0; S[b + 9] = 0; S[b + 10] = (this.rnd() - 0.5) * 9; S[b + 11] = (this.rnd() - 0.5) * k * 0.7; S[b + 12] = (this.rnd() - 0.5) * k * 0.7; S[b + 13] = 0; this.emit('part', S[b + 1], S[b + 2], S[b + 3], part, v);
  }
  // ---------- машины потока против машины игрока и друг друга
  trBox(t, b) { const S = this.S, p = TRAFFIC[S[t + T.type]], k = t + T.crush, y = S[t + T.yaw], dz = (S[k + 1] - S[k]) / 2, dx = (S[k + 3] - S[k + 2]) / 2; b.c = Math.cos(y); b.s = Math.sin(y); b.hz = p.hl - (S[k] + S[k + 1]) / 2; b.hx = p.hw - (S[k + 2] + S[k + 3]) / 2; b.x = S[t + T.x] + dx * b.c + dz * b.s; b.z = S[t + T.z] - dx * b.s + dz * b.c; return b; }
  crash(t) { const S = this.S; if (S[t] === 1) { S[t] = 2; S[t + T.blink] = 2; S[t + T.stuck] = 0; S[t + T.vx] = Math.sin(S[t + T.yaw]) * S[t + T.v]; S[t + T.vz] = Math.cos(S[t + T.yaw]) * S[t + T.v]; S[t + T.wy] = 0; } }
  carHits() {
    const S = this.S, o = OC, a = this.carBox(this.a);
    for (let i = 0; i < NT + NP; i++) { const t = OT + i * T.size; if (!S[t]) continue; const dx = S[t + T.x] - S[o], dz = S[t + T.z] - S[o + 2], p = TRAFFIC[S[t + T.type]], r = p.hl + 3; if (dx * dx + dz * dz > r * r || Math.abs(S[t + T.y] + 0.6 - S[o + 1]) > p.body.H) continue; if (!sat(a, this.trBox(t, this.b))) continue; this.crash(t); this.impact(DT, i, 0.75); this.carBox(a); }
  }
  woken(key) { const S = this.S; for (let i = NT; i < NT + NP; i++) { const t = OT + i * T.size; if (S[t] && S[t + T.key] === key) return true; } return false; }
  wake(b) { // припаркованная машина оживает при первом касании
    const S = this.S; let k = -1; for (let i = NT; i < NT + NP && k < 0; i++) if (!S[OT + i * T.size]) k = i; if (k < 0) k = NT + ((S[W.debris] + b.pk) % NP); const t = OT + k * T.size;
    S.fill(0, t, t + T.size); S[t] = 3; S[t + T.type] = b.type; S[t + T.e] = -1; S[t + T.x] = b.x; S[t + T.y] = b.y0; S[t + T.z] = b.z; S[t + T.yaw] = b.yaw; S[t + T.key] = b.pk; S[t + T.hue] = b.hue;
  }
  spawnTraffic(i, first) { // машина ставится на случайную дорогу рядом с игроком, но вне прямой видимости
    const S = this.S, t = OT + i * T.size, px = S[OC], pz = S[OC + 2], ci = cellOf(px), cj = cellOf(pz);
    for (let k = 0; k < 12; k++) {
      const ni = clamp(ci + Math.floor(this.rnd() * 8) - 3, 0, N - 1), nj = clamp(cj + Math.floor(this.rnd() * 8) - 3, 0, N - 1), n = ni + nj * N, ad = adj[n]; if (!ad.length) continue;
      const q = ad[Math.floor(this.rnd() * ad.length)], e = edges[q.e], s = 12 + this.rnd() * (e.len - 30), d = this.rnd() < 0.5 ? 5.25 : 1.75, fx = e.axis ? 0 : q.d, fz = e.axis ? q.d : 0, x = nodes[n].x + fx * s - fz * d, z = nodes[n].z + fz * s + fx * d, r = Math.hypot(x - px, z - pz); if (r < (first ? 22 : 170) || r > 430) continue;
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
      if ((tick + i) % 30 === 0 && Math.hypot(S[t + T.x] - S[OC], S[t + T.z] - S[OC + 2]) > 460) { this.spawnTraffic(i, false); continue; }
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
  // ---------- краш-тест: разгон до заданной скорости и удар. what: wall, offset, pole, car
  launch(kmh, what) {
    this.S.set(this.init); this.SI.set(this.initI); const v = kmh / 3.6, S = this.S, { x, z } = TEST, X = { wall: x, offset: x + 55.8, pole: x + 85, car: x }[what], Z = { wall: z - 163, offset: z - 148.5, pole: z - 139.4, car: z - 120 }[what];
    this.place(X, Z + Math.max(20, v * 1.1) + this.spec.body.L / 2, Math.PI, v); S[W.test] = 1; for (let i = 0; i < 16; i++) S[OB + i * B.size] = 0;
    if (what === 'car') { const t = OT + NT * T.size; S[t] = 3; S[t + T.type] = 0; S[t + T.e] = -1; S[t + T.x] = x; S[t + T.y] = 0; S[t + T.z] = Z - 2.4; S[t + T.yaw] = Math.PI / 2; S[t + T.key] = -1; S[t + T.hue] = 0.4; }
    this.head = 0; this.ev.length = 0; this.snap();
  }
}
