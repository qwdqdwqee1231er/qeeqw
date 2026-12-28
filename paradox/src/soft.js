// Мягкая машина: чтение JBeam и связь с ядром на C++ (soft/softbody.cpp)
import { build, RATE } from './structure.js';
export function parseJBeam(t) { // нестрогий JSON: комментарии, лишние запятые; строка-объект задаёт параметры следующим строкам
  const d = JSON.parse(t.replace(/\/\*[\s\S]*?\*\/|\/\/.*$/gm, '').replace(/,(\s*[\]}])/g, '$1')), part = Object.values(d)[0], out = {};
  for (const k in part) { const s = part[k]; if (!Array.isArray(s)) { out[k] = s; continue; } const head = s[0].map(h => h.replace(':', '')); let cur = {}; out[k] = []; for (const row of s.slice(1)) if (Array.isArray(row)) { const o = { ...cur }; row.forEach((v, i) => { if (i < head.length) o[head[i]] = v; else Object.assign(o, v); }); out[k].push(o); } else cur = { ...cur, ...row }; }
  return out;
}
export const PHYS = [{ name: 'Низкая', note: '370 узлов, 1900 балок' }, { name: 'Средняя', note: '600 узлов, 3600 балок' }, { name: 'Высокая', note: '1130 узлов, 7800 балок' }];
export const MN = 1280, MB = 8192, MP = 192, SUB = RATE / 120; // SUB: шагов ядра на 1/120 с
let wasm, table; const cars = {};
export function useSoft(module, jbeam) { wasm = module; table = typeof jbeam === 'string' ? parseJBeam(jbeam) : jbeam; } // модуль WebAssembly и таблица прочности
export const core = () => new WebAssembly.Instance(wasm).exports;
export function chassis(sp, q) { // узлы машины в осях игры: нужны физике и рисованию
  const key = sp.id + q; if (cars[key]) return cars[key]; const s = build(sp, q, table), rest = new Float32Array(s.N.length * 3); s.N.forEach((n, i) => rest.set([n.x, n.y - sp.cg, n.z], i * 3)); return cars[key] = { ...s, rest, n: s.N.length, q };
}
const VIEW = ['im', 'fr', 'G', 'K', 'D', 'YT', 'YC', 'U', 'UC', 'L0', 'LM', 'H', 'hy', 'lo', 'hi', 'A', 'B', 'ty', 'bg', 'bp', 'np', 'tp', 'tn', 'gs', 'nw', 'tr', 'tk', 'td', 'ty2', 'tu', 't0', 'wh', 'BX', 'out', 'in', 'wn', 'ref', 'cfg', 'pd', 'pb', 'pm', 'pm0'];
const F64 = Float64Array, F32 = Float32Array, I32 = Int32Array, U16 = Uint16Array, KIND = { im: [F64, MN], fr: [F64, MN], G: [F64, MN * 4], A: [I32, MB], B: [I32, MB], ty: [I32, MB], bg: [U16, MB], bp: [U16, MB], np: [U16, MN], tp: [U16, 2560], tn: [U16, 7680], gs: [I32, 1024], nw: [Uint8Array, MN], tr: [I32, 256], tk: [F32, 64], td: [F32, 64], ty2: [F32, 64], tu: [F32, 64], t0: [F32, 64], wh: [F64, 96], BX: [F64, 288], out: [F64, 32], in: [F64, 16], wn: [I32, 16], ref: [I32, 8], cfg: [I32, 16], pd: [F32, MP], pb: [F32, MP], pm: [F32, MP], pm0: [F32, MP] };
export class Soft {
  constructor() {
    const e = this.e = core(), b = e.memory.buffer, s = e.ptr(0); VIEW.forEach((k, i) => { const [T, n] = KIND[k] || [F32, MB]; this[k] = new T(b, e.ptr(i + 1), n); }); this.state = new Uint8Array(b, s, e.size()); let o = s; const d = (T, n) => { const a = new T(b, o, n); o += a.byteLength; return a; };
    this.p = d(F64, MN * 3); this.v = d(F64, MN * 3); this.om = d(F64, 4); this.ang = d(F64, 4); this.box = d(F64, 240); this.work = d(F64, 1); this.hurt = d(F64, 1); this.L = d(F32, MB); this.ph = d(F32, 64); this.wear = d(F32, MN); this.broken = d(Uint8Array, MB); this.tb = d(Uint8Array, 64); this.idle = d(Uint8Array, MP); this.off = d(Uint8Array, 4); this.cut = [0, 0, 0, 0]; // приводы, которые лопнули
  }
  load(sp, q) {
    const ch = this.ch = chassis(sp, q), { N, BM, special: SP, TR, TO, parts } = ch, w = ch.wt, reg = Math.ceil(BM.length / 4) * 4; this.n = N.length; this.nb = reg + SP.length; if (this.n > MN || this.nb > MB || TR.length > 2560 || TO.length > 64 || parts.length > MP || ch.gs.length > 512) throw new Error('машина не помещается в ядро');
    this.rest = ch.rest; this.w = w; this.sp = sp; this.q = q; for (let i = 0; i < this.n; i++) { this.im[i] = 1 / w[i]; this.fr[i] = parts[N[i].p].mat.friction; this.np[i] = N[i].p; this.nw[i] = N[i].nw || 0; }
    this.A.fill(0); this.B.fill(0); this.L0.fill(1); this.bg.fill(0); this.dummy = []; const sh = this.sh = [], set = (o, i) => { this.A[i] = o.a; this.B[i] = o.b; this.K[i] = o.K; this.D[i] = o.D; this.YT[i] = o.YT ?? 1e12; this.YC[i] = o.YC ?? 1e12; this.U[i] = o.U; this.UC[i] = o.UC ?? 1e12; this.L0[i] = o.L; this.LM[i] = o.LM; this.H[i] = o.H || 0; this.hy[i] = 0; this.bg[i] = o.g || 0; this.bp[i] = o.p; this.ty[i] = o.shock ? 2 : 0; };
    BM.forEach(set); for (let i = BM.length; i < reg; i++) this.dummy.push(i); this.steer = []; SP.forEach((o, k) => { const i = reg + k; set(o, i); if (o.steer) this.steer.push([i, o.steer, o.side]); if (o.shock) { this.lo[i] = o.L - o.shock[0]; this.hi[i] = o.L + o.shock[1]; sh[o.wheel] = i; } });
    ch.gs.forEach((g, i) => { this.gs[i * 2] = g[0]; this.gs[i * 2 + 1] = g[1]; }); TR.forEach((t, i) => { this.tn.set(t, i * 3); const p = t.map(k => N[k].p); this.tp[i] = N[t[0]].p; }); TO.forEach((t, i) => { this.tr.set(t.slice(0, 4), i * 4); [this.tk[i], this.ty2[i], this.tu[i], this.td[i]] = t.slice(4); });
    ch.wheels.forEach(([a, b, u], i) => { this.wn.set([a, b, sh[i], u], i * 4); }); this.ref.set(ch.ref); this.cfg.set([this.n, reg, this.nb, 0, TR.length, TO.length, parts.length]); this.Lr = this.L0.slice(0, this.nb);
    for (let i = 0; i < 4; i++) { const f = i < 2, N0 = sp.mass * 9.81 * (f ? -sp.wr : sp.wf) / (sp.wf - sp.wr) / 2, uns = w.reduce((s, m, k) => s + (this.nw[k] === i + 1 ? m : 0), 0), b = sh[i], a = this.A[b] * 3, c = this.B[b] * 3, cs = (this.rest[c + 1] - this.rest[a + 1]) / this.L0[b]; this.Lr[b] = this.L0[b] + ((N0 - uns * 9.81) / sp.k + N0 / 2.4e5) / cs; this.wh.set([sp.R, 2.4e5, 900, 0, 0, 1, 0.1, 0.15, 0.012, 1.3, N0, 0, 1, 0, 0, 0], i * 24); this.wh.fill(0, i * 24 + 16, i * 24 + 24); this.wh[i * 24 + 20] = 0.16; }
    this.in.set([1, 0, 0.6 * sp.cda, 0.6 * sp.cl, sp.arb * 1.6, sp.arb * 0.3, sp.mass, 0, sp.wf - sp.wr]); const r = ch.ref.map(i => this.rest.subarray(i * 3, i * 3 + 3)); this.fo = [0, 1, 2].map(k => (r[0][k] + r[1][k] + r[2][k] + r[3][k]) / 4); this.e.init();
  }
  place(x, y, z, yaw, v) { const c = Math.cos(yaw), s = Math.sin(yaw), R = this.rest; this.state.fill(0); for (let i = 0; i < this.n * 3; i += 3) { this.p[i] = x + R[i] * c + R[i + 2] * s; this.p[i + 1] = y + R[i + 1]; this.p[i + 2] = z - R[i] * s + R[i + 2] * c; this.v[i] = s * v; this.v[i + 2] = c * v; } this.L.set(this.Lr); for (const i of this.dummy) this.broken[i] = 1; this.om.fill(v / this.sp.R); this.e.rest(); }
  part(name) { return this.ch.byName[name]?.i ?? -1; }
  gone(name) { const i = this.part(name); return i >= 0 && this.pm0[i] > 0 && this.pm[i] === 0; } // не осталось ни одного крепления
  steerTo(a) { for (const [i, arm, sd] of this.steer) this.hy[i] = sd * arm * Math.sin(a); }
  step() { this.e.step(SUB, 1 / RATE); }
  frame(out = {}) { // система координат салона: на неё опираются камера, приборы и рисование
    const p = this.p, v = this.v, r = this.ref, g = (a, k) => p[r[a] * 3 + k], X = [0, 0, 0], Z = [0, 0, 0], c = [0, 0, 0], u = [0, 0, 0]; for (let k = 0; k < 3; k++) { X[k] = g(0, k) - g(1, k) + g(2, k) - g(3, k); Z[k] = g(0, k) + g(1, k) - g(2, k) - g(3, k); for (let a = 0; a < 4; a++) { c[k] += g(a, k) / 4; u[k] += v[r[a] * 3 + k] / 4; } }
    const nz = Math.hypot(...Z); for (let k = 0; k < 3; k++) Z[k] /= nz; const d = X[0] * Z[0] + X[1] * Z[1] + X[2] * Z[2]; for (let k = 0; k < 3; k++) X[k] -= d * Z[k]; const nx = Math.hypot(...X); for (let k = 0; k < 3; k++) X[k] /= nx; const Y = [Z[1] * X[2] - Z[2] * X[1], Z[2] * X[0] - Z[0] * X[2], Z[0] * X[1] - Z[1] * X[0]], f = this.fo;
    out.X = X; out.Y = Y; out.Z = Z; out.o = [0, 1, 2].map(k => c[k] - X[k] * f[0] - Y[k] * f[1] - Z[k] * f[2]); out.u = u;
    const Zd = [0, 0, 0], Xd = [0, 0, 0]; for (let k = 0; k < 3; k++) { const h = a => v[r[a] * 3 + k]; Zd[k] = (h(0) + h(1) - h(2) - h(3)) / nz; Xd[k] = (h(0) - h(1) + h(2) - h(3)) / nx; }
    const cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], w1 = cr(Z, Zd), w2 = cr(X, Xd), t = w2[0] * Z[0] + w2[1] * Z[1] + w2[2] * Z[2], e = w1[0] * Z[0] + w1[1] * Z[1] + w1[2] * Z[2]; out.w = w1.map((q, k) => q + (t - e) * Z[k]);
    out.u = u.map((q, k) => { const c0 = out.o[(k + 1) % 3] - c[(k + 1) % 3], c1 = out.o[(k + 2) % 3] - c[(k + 2) % 3]; return q + out.w[(k + 1) % 3] * c1 - out.w[(k + 2) % 3] * c0; }); return out;
  }
}
