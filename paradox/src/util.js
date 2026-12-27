export const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
export const lerp = (a, b, t) => a + (b - a) * t;
export const smooth = (a, b, v) => { v = clamp((v - a) / (b - a), 0, 1); return v * v * (3 - 2 * v); };
export const wrapPi = a => { a = (a + Math.PI) % (2 * Math.PI); return a < 0 ? a + Math.PI : a - Math.PI; };

// mulberry32: состояние одно целое число, поэтому помещается в вектор состояния мира
export function rngNext(s) { // -> [новое состояние, число 0..1)
  s = (s + 0x6D2B79F5) | 0;
  let t = Math.imul(s ^ (s >>> 15), 1 | s);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  rngNext.v = ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  return s;
}
export function makeRng(seed) { let s = seed | 0; return () => { s = rngNext(s); return rngNext.v; }; }
export const hash2 = (x, y, k = 0) => { let h = Math.imul(x | 0, 374761393) ^ Math.imul(y | 0, 668265263) ^ Math.imul(k | 0, 1274126177); h = Math.imul(h ^ (h >>> 13), 1103515245); return (h ^ (h >>> 16)) | 0; };
