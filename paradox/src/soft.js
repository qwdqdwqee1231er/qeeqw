// Мягкая машина: чтение JBeam и связь с ядром на C++ (soft/softbody.cpp)
export function parseJBeam(t) { // нестрогий JSON: комментарии, лишние запятые; строка-объект задаёт параметры следующим строкам
  const d = JSON.parse(t.replace(/\/\*[\s\S]*?\*\/|\/\/.*$/gm, '').replace(/,(\s*[\]}])/g, '$1')), part = Object.values(d)[0], out = {};
  for (const k in part) { const s = part[k]; if (!Array.isArray(s)) { out[k] = s; continue; } const head = s[0].map(h => h.replace(':', '')); let cur = {}; out[k] = []; for (const row of s.slice(1)) if (Array.isArray(row)) { const o = { ...cur }; row.forEach((v, i) => { if (i < head.length) o[head[i]] = v; else Object.assign(o, v); }); out[k].push(o); } else cur = { ...cur, ...row }; }
  return out;
}
const SUB = 20; // шагов ядра на 1/120 с
let wasm, text; const cars = {};
export function useSoft(module, jbeam) { wasm = module; text = jbeam; } // модуль WebAssembly и тексты vehicles/*.jbeam по id машины
export function chassis(sp) { // узлы машины в осях игры: нужны физике и рисованию
  if (cars[sp.id]) return cars[sp.id]; const j = parseJBeam(text[sp.id]), N = j.nodes, rest = new Float64Array(N.length * 3); N.forEach((q, i) => rest.set([q.posX, q.posZ - sp.cg, -q.posY], i * 3));
  return cars[sp.id] = { j, rest, n: N.length, id: Object.fromEntries(N.map((q, i) => [q.id, i])), names: N.map(q => q.id), grp: N.map(q => q.group) };
}
export class Soft {
  constructor() {
    const e = this.e = new WebAssembly.Instance(wasm).exports, b = e.memory.buffer, D = (i, n) => new Float64Array(b, e.ptr(i), n), I = (i, n) => new Int32Array(b, e.ptr(i), n), MN = 128, MB = 896;
    const s = e.ptr(0); this.state = new Uint8Array(b, s, e.size()); let o = s; const d = n => { const a = new Float64Array(b, o, n); o += n * 8; return a; };
    this.p = d(MN * 3); this.v = d(MN * 3); this.om = d(4); this.ang = d(4); this.L = d(MB); this.box = d(240); this.broken = new Uint8Array(b, o, MB); this.group = new Uint8Array(b, o + MB, 32);
    [this.im, this.fr, this.G, this.K, this.D, this.Y, this.U, this.L0, this.hy, this.lo, this.hi] = [MN, MN, MN * 4, MB, MB, MB, MB, MB, MB, MB, MB].map((n, i) => D(i + 1, n)); [this.A, this.B, this.bg, this.ty] = [0, 1, 2, 3].map(i => I(12 + i, MB)); this.sg = I(16, 192); this.cfg = I(17, 16); this.wh = D(18, 96); this.BX = D(19, 288); this.out = D(20, 32); this.in = D(21, 16); this.wn = I(22, 16); this.ref = I(23, 8);
  }
  load(sp) {
    const ch = chassis(sp), j = ch.j, id = this.id = ch.id, N = j.nodes, B = [...j.beams, ...j.hydros, ...j.shocks]; this.n = N.length; this.nb = B.length; if (this.n > 128 || this.nb > 896 || j.skin.length > 96) throw new Error('машина не помещается в ядро');
    this.names = ch.names; this.grp = ch.grp; this.rest = ch.rest; const w = N.map(q => q.nodeWeight), y = N.map(q => q.posZ), z = N.map(q => -q.posY);
    // массы подгоняются под паспорт: полная масса, высота и продольное место центра тяжести
    for (let it = 0; it < 60; it++) { let m = 0, my = 0, mz = 0, yy = 0, zz = 0; w.forEach((q, i) => { m += q; my += q * y[i]; mz += q * z[i]; }); my /= m; mz /= m; w.forEach((q, i) => { yy += q * (y[i] - my) ** 2; zz += q * (z[i] - mz) ** 2; }); w.forEach((q, i) => { if (!/^w\d|^door|^hood|^trunk|^bumper|^mirror/.test(this.grp[i])) w[i] = q * sp.mass / m * Math.max(0.6, Math.min(1.6, 1 + 0.6 * (sp.cg - my) * (y[i] - my) * m / yy - 0.6 * mz * (z[i] - mz) * m / zz)); }); }
    this.w = w; N.forEach((q, i) => { this.im[i] = 1 / w[i]; this.fr[i] = q.frictionCoef; });
    const grp = this.groups = ['']; const sh = []; this.steer = [];
    B.forEach((q, i) => { const a = this.A[i] = id[q.id1], b = this.B[i] = id[q.id2]; if (a === undefined || b === undefined) throw new Error('нет узла: ' + q.id1 + ' ' + q.id2); const l = Math.hypot(...[0, 1, 2].map(k => this.rest[a * 3 + k] - this.rest[b * 3 + k])); this.L0[i] = l; this.K[i] = q.beamSpring; this.D[i] = q.beamDamp; this.Y[i] = q.beamDeform || 0; this.U[i] = q.beamStrength; this.hy[i] = 0; this.ty[i] = 0; let g = 0; if (q.breakGroup) { g = grp.indexOf(q.breakGroup); if (g < 0) g = grp.push(q.breakGroup) - 1; } this.bg[i] = g; if (q.steerArm) this.steer.push([i, q.steerArm, this.rest[a * 3] > 0 ? 1 : -1]); if (q.shortBound) { this.ty[i] = 2; this.lo[i] = l - q.shortBound; this.hi[i] = l + q.longBound; sh.push(i); } });
    j.wheels.forEach((q, i) => { this.wn[i * 4] = id[q.nodeIn]; this.wn[i * 4 + 1] = id[q.nodeOut]; this.wn[i * 4 + 2] = sh[i]; this.wn[i * 4 + 3] = id[q.ballJointUp]; }); j.skin.forEach((q, i) => { this.sg[i * 2] = id[q.id1]; this.sg[i * 2 + 1] = id[q.id2]; }); this.ref.set([...j.refNodes[0] ? [j.refNodes[0].left, j.refNodes[0].right, j.refNodes[1].left, j.refNodes[1].right] : []].map(q => id[q]));
    this.cfg.set([this.n, this.nb, 0, j.skin.length]); this.sp = sp; this.sh = sh; this.Lr = this.L0.slice();
    for (let i = 0; i < 4; i++) { const f = i < 2, N0 = sp.mass * 9.81 * (f ? -sp.wr : sp.wf) / (sp.wf - sp.wr) / 2, uns = this.grp.reduce((s, g, k) => s + (g === 'w' + i ? w[k] : 0), 0), b = sh[i], a = this.A[b] * 3, c = this.B[b] * 3, cs = (this.rest[c + 1] - this.rest[a + 1]) / this.L0[b]; this.Lr[b] = this.L0[b] + ((N0 - uns * 9.81) / sp.k + N0 / 2.4e5) / cs; this.K[b] = sp.k; this.wh.set([sp.R, 2.4e5, 900, 0, 0, 1, 0.1, 0.15, 0.012, 1.3, N0, 0, 1, 0, 0, 0], i * 24); this.wh[i * 24 + 21] = 1; this.wh[i * 24 + 20] = 0.16; }
    this.in.set([1, 0, 0.6 * sp.cda, 0.6 * sp.cl, sp.arb * 1.6, sp.arb * 0.3, sp.mass, 0, sp.wf - sp.wr]); const r = [...this.ref].slice(0, 4).map(i => this.rest.subarray(i * 3, i * 3 + 3)); this.fo = [0, 1, 2].map(k => (r[0][k] + r[1][k] + r[2][k] + r[3][k]) / 4);
  }
  place(x, y, z, yaw, v) { const c = Math.cos(yaw), s = Math.sin(yaw), R = this.rest; this.state.fill(0); for (let i = 0; i < this.n * 3; i += 3) { this.p[i] = x + R[i] * c + R[i + 2] * s; this.p[i + 1] = y + R[i + 1]; this.p[i + 2] = z - R[i] * s + R[i + 2] * c; this.v[i] = s * v; this.v[i + 2] = c * v; } this.L.set(this.Lr); this.om.fill(v / this.sp.R); }
  gone(name) { return !!this.group[this.groups.indexOf(name)]; }
  steerTo(a) { for (const [i, arm, sd] of this.steer) this.hy[i] = sd * arm * Math.sin(a); }
  step() { this.e.step(SUB, 1 / 120 / SUB); }
  frame(out = {}) { // система координат салона: на неё опираются камера, приборы и рисование
    const p = this.p, v = this.v, r = this.ref, g = (a, k) => p[r[a] * 3 + k], X = [0, 0, 0], Z = [0, 0, 0], c = [0, 0, 0], u = [0, 0, 0]; for (let k = 0; k < 3; k++) { X[k] = g(0, k) - g(1, k) + g(2, k) - g(3, k); Z[k] = g(0, k) + g(1, k) - g(2, k) - g(3, k); for (let a = 0; a < 4; a++) { c[k] += g(a, k) / 4; u[k] += v[r[a] * 3 + k] / 4; } }
    const nz = Math.hypot(...Z); for (let k = 0; k < 3; k++) Z[k] /= nz; const d = X[0] * Z[0] + X[1] * Z[1] + X[2] * Z[2]; for (let k = 0; k < 3; k++) X[k] -= d * Z[k]; const nx = Math.hypot(...X); for (let k = 0; k < 3; k++) X[k] /= nx; const Y = [Z[1] * X[2] - Z[2] * X[1], Z[2] * X[0] - Z[0] * X[2], Z[0] * X[1] - Z[1] * X[0]], f = this.fo;
    out.X = X; out.Y = Y; out.Z = Z; out.o = [0, 1, 2].map(k => c[k] - X[k] * f[0] - Y[k] * f[1] - Z[k] * f[2]); out.u = u;
    const Zd = [0, 0, 0], Xd = [0, 0, 0]; for (let k = 0; k < 3; k++) { const h = a => v[r[a] * 3 + k]; Zd[k] = (h(0) + h(1) - h(2) - h(3)) / nz; Xd[k] = (h(0) - h(1) + h(2) - h(3)) / nx; }
    const cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], w1 = cr(Z, Zd), w2 = cr(X, Xd), t = w2[0] * Z[0] + w2[1] * Z[1] + w2[2] * Z[2], e = w1[0] * Z[0] + w1[1] * Z[1] + w1[2] * Z[2]; out.w = w1.map((q, k) => q + (t - e) * Z[k]);
    out.u = u.map((q, k) => { const c0 = out.o[(k + 1) % 3] - c[(k + 1) % 3], c1 = out.o[(k + 2) % 3] - c[(k + 2) % 3]; return q + out.w[(k + 1) % 3] * c1 - out.w[(k + 2) % 3] * c0; }); return out;
  }
}
