// Чертёж машины → vehicles/*.jbeam. Оси как в BeamNG и Blender: x влево, y назад, z вверх от земли
import { writeFileSync } from 'node:fs';
import { CARS } from '../src/cars.js';
const r = v => +v.toFixed(3), lerp = (a, b, t) => a + (b - a) * t;
export function gen(sp) {
  const b = sp.body, F = b.L / 2, W = b.W / 2, N = [], BM = [], ids = {}, hatch = b.style !== 'coupe';
  const node = (id, x, h, z, w, g) => { ids[id] = [x, h, z]; N.push([id, r(x), r(-z), r(h), w, g]); }, dist = (p, q) => Math.hypot(...ids[p].map((v, i) => v - ids[q][i]));
  const beam = (p, q, k, d, y, u, g, o) => BM.push([p, q, k, d, y, u, g, o]);
  const belt = z => z > b.ws[0] ? lerp(b.hood, b.nose + 0.06, (z - b.ws[0]) / (F - b.ws[0])) : z < b.rw[1] ? b.deck : lerp(b.deck, b.hood, (z - b.rw[1]) / (b.ws[0] - b.rw[1]));
  // сечения кузова спереди назад: A радиатор, S стойки, W моторный щит, B средняя стойка, Q задние сиденья, T задние стойки, R задняя панель
  const Z = { A: F - 0.28, S: sp.wf, W: b.ws[0] + 0.03, B: -0.42, Q: sp.wr + sp.R + 0.16, T: sp.wr, R: -F + 0.26 }, sec = Object.keys(Z), cabin = 'WBQ', sect = {};
  for (const s of sec) { const c = cabin.includes(s), low = c ? W - 0.1 : 0.42, up = W - (s === 'A' || s === 'R' ? 0.13 : 0.08); sect[s] = [];
    for (const [k, q] of [['l', 1], ['r', -1]]) { node(s + 'd' + k, q * low, b.bot + (c ? 0.05 : 0.1), Z[s], c ? 14 : 8, 'chassis'); node(s + 'u' + k, q * up, belt(Z[s]), Z[s], c ? 9 : 6, 'chassis'); node(s + 'm' + k, q * 0.42, b.bot + 0.34, Z[s], c ? 12 : 9, 'rail'); sect[s].push(s + 'd' + k, s + 'u' + k, s + 'm' + k); } }
  const roof = []; for (const [n, z] of [['F', b.ws[1]], ['R', b.rw[0]]]) for (const [k, q] of [['l', 1], ['r', -1]]) { node('H' + n + k, q * W * b.roofW, b.H - 0.03, z, 7, 'roof'); roof.push('H' + n + k); }
  const pairs = (a, f) => { for (let i = 0; i < a.length; i++) for (let j = i + 1; j < a.length; j++) f(a[i], a[j]); };
  // предел текучести задаёт материал и сечение: лонжерон 58 кН, порог 34, верх крыла 20, раскосы 8; салон в разы прочнее
  for (const s of sec) { const c = cabin.includes(s); pairs(sect[s], (p, q) => beam(p, q, 3e6, 420, c ? 95e3 : 26e3, c ? 4e5 : 1.6e5)); }
  sec.slice(1).forEach((s, i) => { const o = sec[i], c = cabin.includes(s) && cabin.includes(o), rear = i > 3; for (const p of sect[o]) for (const q of sect[s]) { const same = p.slice(1) === q.slice(1), side = p[2] === q[2]; if (!same && !side && p[1] !== q[1]) continue; const t = p[1]; beam(p, q, same ? 3e6 : 1.6e6, 420, (same ? { m: 58e3, d: 34e3, u: 20e3 }[t] : 8e3) * (c ? 3.4 : rear ? 0.8 : 1) * sp.mass / 1380, c ? 6e5 : 2.2e5); } });
  pairs(roof, (p, q) => beam(p, q, 2e6, 300, 42e3, 3e5)); for (const h of roof) for (const s of 'WBQ') for (const p of sect[s]) if (p[1] === 'u' && (p[2] === h[2] || s !== 'B')) beam(h, p, 2e6, 300, p[2] === h[2] ? 38e3 : 14e3, 3e5);
  // двигатель: жёсткий тяжёлый блок на опорах
  const eng = []; for (const x of [0.24, -0.24]) for (const h of [b.bot + 0.12, b.bot + 0.5]) for (const z of [sp.wf - 0.18, sp.wf + 0.3]) { const id = 'E' + eng.length; node(id, x, h, z, 21, 'engine'); eng.push(id); }
  pairs(eng, (p, q) => beam(p, q, 5e6, 600, 9e5, 9e6)); for (const e of eng) for (const s of 'ASW') for (const p of sect[s]) if (p[1] !== 'u' && dist(e, p) < 0.75) beam(e, p, 7e5, 500, 13e3, 6e4, 'engineMount');
  // навесные детали: свой металл или пластик, крепления рвутся по пределу прочности
  const panel = (name, rows, w, k, y, att, hold, tear) => { const id = []; rows.forEach((row, i) => row.forEach((p, j) => { const n = name + i + j; node(n, ...p, w, name); id.push(n); })); pairs(id, (p, q) => { if (dist(p, q) < 1.15) beam(p, q, k, 45, y, 1e6); }); for (const n of id) for (const a of att) if (dist(n, a) < 0.95 && (Math.sign(ids[n][0]) !== -Math.sign(ids[a][0]) || Math.abs(ids[n][0]) < 0.5)) beam(n, a, 2.2e5, 60, hold, tear, name); return id; };
  const bar = (s, h0, h1) => [h0, h1].map(h => [1, 0.52, 0, -0.52, -1].map(q => [q * (W - 0.07), h, s * (F - (Math.abs(q) === 1 ? 0.24 : Math.abs(q) > 0.1 ? 0.05 : 0.01))]));
  panel('bumperF', bar(1, b.bot + 0.1, b.bot + 0.38), 1.3, 1.6e5, 1300, sect.A, 2600, 6500); panel('bumperR', bar(-1, b.bot + 0.14, b.bot + 0.42), 1.2, 1.6e5, 1300, sect.R, 2600, 6500);
  const sheet = zs => zs.map(z => [1, 0, -1].map(q => [q * (W - 0.24), belt(z) + (q ? 0.02 : 0.045), z]));
  panel('hood', sheet([F - 0.24, (F + b.ws[0]) / 2 - 0.05, b.ws[0] + 0.08]), 2.1, 2.4e5, 2300, [...sect.A, ...sect.W, 'Sml', 'Smr'].filter(p => p[1] !== 'd'), 5200, 9000);
  panel('trunk', hatch ? [[1, 0, -1].map(q => [q * (W * b.roofW - 0.06), b.H - 0.1, b.rw[0] - 0.05]), [1, 0, -1].map(q => [q * (W - 0.2), b.deck, b.rw[1] - 0.02]), [1, 0, -1].map(q => [q * (W - 0.2), b.bot + 0.5, -F + 0.12])] : sheet([b.rw[1] - 0.06, -F + 0.13]), 2.3, 2.4e5, 2300, [...sect.R, ...sect.Q, ...(hatch ? ['HRl', 'HRr'] : sect.T), 'Tml', 'Tmr'].filter(p => p[1] !== 'd'), 5200, 9000);
  for (const [k, q] of [['l', 1], ['r', -1]]) { const d = 'door' + k.toUpperCase(), z = [b.ws[0] - 0.06, 0.12, Z.B + 0.06]; const id = panel(d, [b.bot + 0.14, belt(0) - 0.03].map(h => z.map(v => [q * (W - 0.02), h, v])), 3.4, 4e5, 4200, [...sect.W, ...sect.B].filter(p => p[1] !== 'm' && p[2] === k), 9000, 14000);
    const m = 'mirror' + k.toUpperCase(); node(m, q * (W + 0.09), belt(0) + 0.14, b.ws[0] - 0.22, 0.9, m); for (const p of ['Wu' + k, 'HF' + k, id[4], id[3]]) beam(m, p, 6e4, 12, 900, 2200, m); }
  // подвеска: ступица из пяти узлов, рычаги, тяга, стойка. Тяга спереди впереди оси, сзади позади: под боковой силой машина сама стремится выпрямиться
  const wheels = []; [['S', 'A', 'W', sp.wf], ['T', 'R', 'Q', sp.wr]].forEach(([s, a, w, z], ax) => [['l', 1], ['r', -1]].forEach(([k, q], i) => { const c = 'w' + (ax * 2 + i), t = sp.tw, R = sp.R, u = sp.mass > 1700 ? 11 : sp.mass < 1200 ? 6.6 : 8, o = k === 'l' ? 'r' : 'l'; node(c + 'a', q * (t - 0.1), R, z, u, c); node(c + 'b', q * (t + 0.06), R, z, u, c); node(c + 'u', q * (t - 0.11), R + 0.2, z + 0.02, u * 0.7, c); node(c + 'd', q * (t - 0.09), R - 0.14, z + 0.045, u * 0.8, c); node(c + 't', q * (t - 0.12), R - 0.04, z + (ax ? -0.16 : 0.18), u * 0.6, c);
    pairs(['a', 'b', 'u', 'd', 't'].map(v => c + v), (p, g) => beam(p, g, 2.6e6, 300, 9e4, 4e5)); const arm = (p, g, y, br, k = 2.4e6) => beam(p, g, k, 1500, y, br, 'susp' + (ax * 2 + i));
    arm(c + 'd', s + 'd' + k, 30e3, 85e3, 7e6); arm(c + 'd', a + 'd' + k, 24e3, 85e3); arm(c + 'd', w + 'd' + k, 24e3, 85e3); arm(c + 'u', s + 'm' + k, 22e3, 62e3, 5e6); arm(c + 'u', a + 'm' + k, 14e3, 62e3); arm(c + 'u', w + 'm' + k, 14e3, 62e3);
    beam(c + 't', s + 'd' + o, 2.2e6, 2200, 16e3, 5e4, null, ax ? undefined : { steer: 0.15 }); beam(c + 'd', s + 'u' + k, sp.k, sp.c, 0, 9e4, null, { shock: [0.13, 0.12] }); wheels.push([c + 'a', c + 'b', c + 'u']); }));
  const skin = []; const ring = h => ['A' + h + 'l', 'S' + h + 'l', 'W' + h + 'l', 'B' + h + 'l', 'Q' + h + 'l', 'T' + h + 'l', 'R' + h + 'l', 'R' + h + 'r', 'T' + h + 'r', 'Q' + h + 'r', 'B' + h + 'r', 'W' + h + 'r', 'S' + h + 'r', 'A' + h + 'r'].filter(p => h === 'u' || !/^[AST R]/.test(p));
  const loop = a => a.forEach((p, i) => skin.push([p, a[(i + 1) % a.length]])); loop(ring('u')); for (const i of [0, 1]) { const f = [0, 1, 2, 3, 4].map(j => 'bumperF' + i + j).reverse(), e = [0, 1, 2, 3, 4].map(j => 'bumperR' + i + j); f.slice(1).forEach((p, j) => skin.push([f[j], p])); e.slice(1).forEach((p, j) => skin.push([e[j], p])); }
  for (const s of ['Am', 'Rm']) skin.push(s === 'Am' ? ['Amr', 'Aml'] : ['Rml', 'Rmr']); for (const s of ['doorL', 'doorR']) for (const i of [0, 1]) for (const j of [0, 1]) skin.push(s === 'doorL' ? [s + i + j, s + i + (j + 1)] : [s + i + (j + 1), s + i + j]);
  // запись: строка-объект меняет параметры всех следующих строк, как в JBeam
  const L = [], q = v => JSON.stringify(v), opt = (cur, nx) => { const d = {}; for (const k in nx) if (nx[k] !== cur[k]) d[k] = cur[k] = nx[k]; if (Object.keys(d).length) L.push('    ' + q(d) + ','); };
  L.push('{', `"${sp.id}": {`, `  "information": {"name": ${q(sp.name)}, "authors": "PARADOX"},`, '  "slotType": "main",', `  "refNodes": [["left:","right:"], ["Wdl","Wdr"], ["Qdl","Qdr"]],`, '  "nodes": [', '    ["id", "posX", "posY", "posZ"],');
  let c = {}; for (const [id, x, y, z, w, g] of N) { opt(c, { nodeWeight: w, group: g, frictionCoef: g.startsWith('bumper') ? 0.45 : 0.55 }); L.push(`    ${q([id, x, y, z])},`); } L.push('  ],', '  "beams": [', '    ["id1:", "id2:"],');
  c = {}; for (const [p, g, k, d, y, u, grp, o] of BM) { if (o) continue; opt(c, { beamSpring: k, beamDamp: d, beamDeform: Math.round(y), beamStrength: Math.round(u), breakGroup: grp && !grp.startsWith('susp') && grp !== 'engineMount' ? grp : '' }); L.push(`    ["${p}", "${g}"],`); }
  L.push('  ],', '  "hydros": [', '    ["id1:", "id2:"],'); for (const [p, g, k, d, y, u, , o] of BM) if (o?.steer) L.push(`    ["${p}", "${g}", ${q({ beamSpring: k, beamDamp: d, beamDeform: y, beamStrength: u, steerArm: o.steer })}],`);
  L.push('  ],', '  "shocks": [', '    ["id1:", "id2:"],'); for (const [p, g, k, d, , u, , o] of BM) if (o?.shock) L.push(`    ["${p}", "${g}", ${q({ beamSpring: k, beamDamp: d, beamStrength: u, shortBound: o.shock[0], longBound: o.shock[1] })}],`);
  L.push('  ],', '  "wheels": [', '    ["nodeIn:", "nodeOut:", "ballJointUp:"],', ...wheels.map(w => `    ${q(w)},`), '  ],', '  "skin": [', '    ["id1:", "id2:"],', ...skin.map(s => `    ${q(s)},`), '  ],', '}', '}'); return L.join('\n') + '\n';
}
for (const s of CARS) writeFileSync(new URL(`../vehicles/${s.id}.jbeam`, import.meta.url), gen(s));
