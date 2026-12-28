// Мягкое тело: узлы с массой и балки между ними, 2040 шагов в секунду. Собирается clang в WebAssembly с SIMD.
// Координаты мира: X влево, Y вверх, Z вперёд. У балки своя упругость, вязкость, текучесть на растяжение и на сжатие, упрочнение, разрыв.
#include <wasm_simd128.h>
typedef double f; typedef float s; typedef v128_t V; typedef unsigned char u8; typedef unsigned short u16;
enum { MN = 1280, MB = 8192, MP = 192, MG = 512, MR = 64, MT = 2560, MX = 24, MC = 4096 };
struct State { f p[MN * 3], v[MN * 3], om[4], ang[4], box[MX * 10], work, hurt; s L[MB], ph[MR], wear[MN]; u8 broken[MB], tb[MR], idle[MP], off[4]; } S; // всё, что нужно для перемотки
static f im[MN], fr[MN], G[MN * 4]; // 1/масса, трение, плоскость земли под узлом
static s K[MB], D[MB], YT[MB], YC[MB], U[MB], UC[MB], L0[MB], LM[MB], H[MB], hy[MB], lo[MB], hi[MB], iL[MB]; static V M[MB / 4];
static int A[MB], B[MB], ty[MB], cfg[16]; static u16 bg[MB], bp[MB], np[MN], tp[MT], tn[MT * 3]; static int gs[MG * 2]; static u8 nw[MN]; // cfg: узлы, обычные балки (кратно 4), все балки, коробки, треугольники, торсионы, детали
static int tr[MR * 4]; static s tk[MR], td[MR], ty2[MR], tu[MR], t0[MR], ta[MR];
static f wh[4 * 24], BX[MX * 12], out[32], in[16]; static int wn[4 * 4], ref[8]; static s pd[MP], pb[MP], pm[MP], pm0[MP];
static s P4[MN * 4] __attribute__((aligned(16))), V4[MN * 4] __attribute__((aligned(16))), F4[MN * 4] __attribute__((aligned(16)));
static u8 skip[MB / 4], sleep[MN], adj[MN * MN / 8]; static int cn, ca[MC], ct[MC]; static s cs[MC]; static int pn, pk[1024], pt[1024]; static s ps[1024], pcx[1024], pcz[1024];
#define EX(n) extern "C" __attribute__((export_name(#n)))
EX(ptr) void *ptr(int i) { void *t[] = { &S, im, fr, G, K, D, YT, YC, U, UC, L0, LM, H, hy, lo, hi, A, B, ty, bg, bp, np, tp, tn, gs, nw, tr, tk, td, ty2, tu, t0, wh, BX, out, in, wn, ref, cfg, pd, pb, pm, pm0 }; return t[i]; }
EX(size) int size() { return sizeof(State); }
static inline f sq(f x) { return __builtin_sqrt(x); }
static inline f ab(f x) { return x < 0 ? -x : x; }
static inline f mn(f a, f b) { return a < b ? a : b; }
static inline f mx(f a, f b) { return a > b ? a : b; }
static inline f cl(f x, f a, f b) { return x < a ? a : x > b ? b : x; }
static f atan2_(f y, f x) { const f a = mn(ab(x), ab(y)) / mx(1e-12, mx(ab(x), ab(y))), q = a * a; f r = ((-0.0464964749 * q + 0.15931422) * q - 0.327622764) * q * a + a; if (ab(y) > ab(x)) r = 1.57079637 - r; if (x < 0) r = 3.14159274 - r; return y < 0 ? -r : r; }
static void cut(int i) { // лопнула балка: точка крепления рвётся целиком, обычная балка одна
  const int g = bg[i], a = g ? gs[g * 2] : i, b = g ? gs[g * 2 + 1] : i + 1; S.hurt = 1;
  for (int j = a; j < b; j++) { S.broken[j] = 1; ((int *)M)[j] = 0; }
}
#define LD(P, k) wasm_v128_load(P + (k) * 4)
#define SH(a, b, i, j, k, l) wasm_i32x4_shuffle(a, b, i, j, k, l)
static void beams() {
  const int n = cfg[1]; const V one = wasm_f32x4_splat(1), third = wasm_f32x4_splat(0.35f), tiny = wasm_f32x4_splat(1e-6f);
  for (int i = 0; i < n; i += 4) {
    if (skip[i >> 2]) continue; const int *a = A + i, *b = B + i;
    const V d0 = wasm_f32x4_sub(LD(P4, b[0]), LD(P4, a[0])), d1 = wasm_f32x4_sub(LD(P4, b[1]), LD(P4, a[1])), d2 = wasm_f32x4_sub(LD(P4, b[2]), LD(P4, a[2])), d3 = wasm_f32x4_sub(LD(P4, b[3]), LD(P4, a[3]));
    const V e0 = wasm_f32x4_sub(LD(V4, b[0]), LD(V4, a[0])), e1 = wasm_f32x4_sub(LD(V4, b[1]), LD(V4, a[1])), e2 = wasm_f32x4_sub(LD(V4, b[2]), LD(V4, a[2])), e3 = wasm_f32x4_sub(LD(V4, b[3]), LD(V4, a[3]));
    V p = SH(d0, d1, 0, 1, 4, 5), q0 = SH(d2, d3, 0, 1, 4, 5), r = SH(d0, d1, 2, 3, 6, 7), t = SH(d2, d3, 2, 3, 6, 7); const V x = SH(p, q0, 0, 2, 4, 6), y = SH(p, q0, 1, 3, 5, 7), z = SH(r, t, 0, 2, 4, 6);
    p = SH(e0, e1, 0, 1, 4, 5); q0 = SH(e2, e3, 0, 1, 4, 5); r = SH(e0, e1, 2, 3, 6, 7); t = SH(e2, e3, 2, 3, 6, 7); const V vx = SH(p, q0, 0, 2, 4, 6), vy = SH(p, q0, 1, 3, 5, 7), vz = SH(r, t, 0, 2, 4, 6);
    const V l = wasm_f32x4_sqrt(wasm_f32x4_add(wasm_f32x4_add(wasm_f32x4_mul(x, x), wasm_f32x4_mul(y, y)), wasm_f32x4_add(wasm_f32x4_mul(z, z), tiny))), il = wasm_f32x4_div(one, l);
    const V vr = wasm_f32x4_mul(il, wasm_f32x4_add(wasm_f32x4_add(wasm_f32x4_mul(x, vx), wasm_f32x4_mul(y, vy)), wasm_f32x4_mul(z, vz)));
    const V Li = wasm_v128_load(S.L + i), k = wasm_v128_load(K + i); V q = wasm_f32x4_mul(k, wasm_f32x4_sub(l, Li));
    const V h = wasm_f32x4_add(one, wasm_f32x4_mul(wasm_v128_load(H + i), wasm_f32x4_abs(wasm_f32x4_sub(wasm_f32x4_mul(Li, wasm_v128_load(iL + i)), one)))); // металл упрочняется по мере смятия
    const V yt = wasm_f32x4_mul(h, wasm_v128_load(YT + i)), yc = wasm_f32x4_mul(h, wasm_v128_load(YC + i));
    const V bad = wasm_v128_and(M[i >> 2], wasm_v128_or(wasm_v128_or(wasm_f32x4_gt(q, yt), wasm_f32x4_lt(q, wasm_f32x4_neg(yc))), wasm_v128_or(wasm_v128_or(wasm_f32x4_gt(q, wasm_v128_load(U + i)), wasm_f32x4_lt(q, wasm_f32x4_neg(wasm_v128_load(UC + i)))), wasm_f32x4_gt(l, wasm_v128_load(LM + i)))));
    if (wasm_v128_any_true(bad)) {
      s qa[4], la[4], ya[4], yb[4]; int ba[4]; wasm_v128_store(qa, q); wasm_v128_store(la, l); wasm_v128_store(ya, yt); wasm_v128_store(yb, yc); wasm_v128_store(ba, bad);
      for (int c = 0; c < 4; c++) if (ba[c]) {
        const int j = i + c; if (qa[c] > U[j] || qa[c] < -UC[j] || la[c] > LM[j]) { cut(j); continue; }
        const s F = qa[c] > 0 ? ya[c] : -yb[c]; s L = la[c] - F / K[j]; if (L < L0[j] * 0.3f) L = L0[j] * 0.3f; S.work += (L - S.L[j]) * F; S.L[j] = L; qa[c] = K[j] * (la[c] - L); if (L < L0[j] * 0.97f || L > L0[j] * 1.03f) S.hurt = 1;
      }
      q = wasm_v128_load(qa);
    }
    const V dl = wasm_f32x4_mul(third, yt), dm = wasm_f32x4_max(wasm_f32x4_neg(dl), wasm_f32x4_min(dl, wasm_f32x4_mul(vr, wasm_v128_load(D + i)))), w = wasm_v128_and(M[i >> 2], wasm_f32x4_mul(il, wasm_f32x4_add(q, dm)));
#define PUT(c, d) { const V g = wasm_f32x4_mul(d, SH(w, w, c, c, c, c)); wasm_v128_store(F4 + a[c] * 4, wasm_f32x4_add(LD(F4, a[c]), g)); wasm_v128_store(F4 + b[c] * 4, wasm_f32x4_sub(LD(F4, b[c]), g)); }
    PUT(0, d0) PUT(1, d1) PUT(2, d2) PUT(3, d3)
  }
  for (int i = n; i < cfg[2]; i++) { // амортизаторы и рулевые тяги
    if (S.broken[i]) continue; const s *a = P4 + A[i] * 4, *b = P4 + B[i] * 4, *va = V4 + A[i] * 4, *vb = V4 + B[i] * 4; const f dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2], l = sq(dx * dx + dy * dy + dz * dz), il2 = 1 / mx(1e-6, l), vr = ((vb[0] - va[0]) * dx + (vb[1] - va[1]) * dy + (vb[2] - va[2]) * dz) * il2; f q = K[i] * (l - S.L[i] - hy[i]);
    if (ty[i] == 2) { if (l > hi[i]) q += (l - hi[i]) * K[i] * 12; else if (l < lo[i]) q += (l - lo[i]) * K[i] * 12; if (ab(q) > U[i]) { cut(i); continue; } }
    else { if (q > U[i] || l > LM[i]) { cut(i); continue; } if (ab(q) > YT[i]) { const f F = q > 0 ? YT[i] : -YT[i], L = mx(l - hy[i] - F / K[i], L0[i] * 0.14); S.work += (L - S.L[i]) * F; S.L[i] = L; q = F; S.hurt = 1; } }
    const f w = (q + D[i] * vr) * il2; s *fa = F4 + A[i] * 4, *fb = F4 + B[i] * 4; fa[0] += dx * w; fa[1] += dy * w; fa[2] += dz * w; fb[0] -= dx * w; fb[1] -= dy * w; fb[2] -= dz * w;
  }
}
static f angle(const s *a, const s *b, const s *c, const s *d, f *n1, f *n2, f *e, f &el) { // двугранный угол вокруг оси b–c
  f u[3], w[3]; for (int k = 0; k < 3; k++) { e[k] = c[k] - b[k]; u[k] = a[k] - b[k]; w[k] = d[k] - b[k]; }
  n1[0] = u[1] * e[2] - u[2] * e[1]; n1[1] = u[2] * e[0] - u[0] * e[2]; n1[2] = u[0] * e[1] - u[1] * e[0]; n2[0] = e[1] * w[2] - e[2] * w[1]; n2[1] = e[2] * w[0] - e[0] * w[2]; n2[2] = e[0] * w[1] - e[1] * w[0];
  el = sq(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) + 1e-9; const f cx = n1[1] * n2[2] - n1[2] * n2[1], cy = n1[2] * n2[0] - n1[0] * n2[2], cz = n1[0] * n2[1] - n1[1] * n2[0];
  return atan2_((cx * e[0] + cy * e[1] + cz * e[2]) / el, n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2]);
}
static f wrap(f x) { return x > 3.14159265 ? x - 6.2831853 : x < -3.14159265 ? x + 6.2831853 : x; }
static void torsion() {
  for (int i = 0; i < cfg[5]; i++) {
    if (S.tb[i]) continue; const int *t = tr + i * 4; f n1[3], n2[3], e[3], el; const s *a = P4 + t[0] * 4, *b = P4 + t[1] * 4, *c = P4 + t[2] * 4, *d = P4 + t[3] * 4;
    const f ph = angle(a, b, c, d, n1, n2, e, el), q1 = n1[0] * n1[0] + n1[1] * n1[1] + n1[2] * n1[2], q2 = n2[0] * n2[0] + n2[1] * n2[1] + n2[2] * n2[2]; if (q1 < 1e-8 || q2 < 1e-8) continue;
    const f sh = mn(1, mn(q1, q2) / (el * el) / ta[i]); f T = tk[i] * wrap(ph - S.ph[i]), y = ty2[i]; if (ab(T) > y) { S.ph[i] = wrap(ph - (T > 0 ? y : -y) / tk[i]); T = T > 0 ? y : -y; const f bend = ab(wrap(S.ph[i] - t0[i])); if (bend > 0.08) S.hurt = 1; if (bend > tu[i]) { S.tb[i] = 1; continue; } }
    f ga[3], gd[3], w = 0, uu = 0, ww = 0; for (int k = 0; k < 3; k++) { ga[k] = n1[k] * el / q1; gd[k] = n2[k] * el / q2; uu += (a[k] - b[k]) * e[k]; ww += (d[k] - b[k]) * e[k]; } uu /= el * el; ww /= el * el;
    const s *v0 = V4 + t[0] * 4, *v1 = V4 + t[1] * 4, *v2 = V4 + t[2] * 4, *v3 = V4 + t[3] * 4; f gb[3], gc[3]; for (int k = 0; k < 3; k++) { gb[k] = -(1 - uu) * ga[k] - (1 - ww) * gd[k]; gc[k] = -uu * ga[k] - ww * gd[k]; w += ga[k] * v0[k] + gb[k] * v1[k] + gc[k] * v2[k] + gd[k] * v3[k]; }
    T = -(T + cl(w * td[i], -y, y)) * sh * sh; // сила против роста угла
    for (int k = 0; k < 3; k++) { F4[t[0] * 4 + k] += T * ga[k]; F4[t[1] * 4 + k] += T * gb[k]; F4[t[2] * 4 + k] += T * gc[k]; F4[t[3] * 4 + k] += T * gd[k]; }
  }
}
static void push(int a, f x, f y, f z) { a *= 4; F4[a] += x; F4[a + 1] += y; F4[a + 2] += z; }
// in: 0 помощь водителю, 1 ручник, 2 сопротивление на м/с, 3 прижим, 4 стабилизатор перед, 5 зад, 6 масса, 7 задняя передача, 8 база
// wh на колесо: 0 радиус, 1 жёсткость шины, 2 вязкость, 3 момент привода, 4 момент тормоза, 5 сцепление, 6 kp, 7 ap, 8 качение, 9 инерция, 10 N0, 11..14 плоскость, 15 рыхлый; выход 16 нагрузка, 17 скольжение, 18 ход, 19 удар в шину, 22 трение о кузов
static void wheels(f dt, const f *up) {
  for (int i = 0; i < 4; i++) {
    f *w = wh + i * 24; w[16] = w[17] = 0; if (S.off[i]) continue; const int a = wn[i * 4] * 3, b = wn[i * 4 + 1] * 3; f p[3], v[3], ax[3];
    for (int k = 0; k < 3; k++) { p[k] = (S.p[a + k] + S.p[b + k]) / 2; v[k] = (S.v[a + k] + S.v[b + k]) / 2; ax[k] = (S.p[b + k] - S.p[a + k]) * (i & 1 ? -1 : 1); }
    const f al = 1 / mx(1e-6, sq(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2])); for (int k = 0; k < 3; k++) ax[k] *= al;
    const f *n = w + 11, R = w[0]; f om = S.om[i]; const f h = p[0] * n[0] + p[1] * n[1] + p[2] * n[2] - n[3], tilt = ab(ax[0] * n[0] + ax[1] * n[1] + ax[2] * n[2]), Re = R * sq(mx(0.05, 1 - tilt * tilt)), c = Re - h;
    const f I = w[9]; f Tb = w[4] + w[22], drv = w[3];
    if (c <= 0) { om += drv / I * dt; const f q = Tb / I * dt; om = ab(om) < q ? 0 : om - (om < 0 ? -q : q); S.om[i] = cl(om, -330, 330); S.ang[i] += S.om[i] * dt; continue; }
    const f vn = v[0] * n[0] + v[1] * n[1] + v[2] * n[2]; f N = cl(w[1] * c * (c > 0.09 ? 1 + (c - 0.09) * 40 : 1) - w[2] * vn, 0, w[10] * 14); w[16] = N;
    f fx = ax[1] * n[2] - ax[2] * n[1], fy = ax[2] * n[0] - ax[0] * n[2], fz = ax[0] * n[1] - ax[1] * n[0]; const f fl = 1 / mx(1e-6, sq(fx * fx + fy * fy + fz * fz)); fx *= fl; fy *= fl; fz *= fl;
    const f sx = n[1] * fz - n[2] * fy, sy = n[2] * fx - n[0] * fz, sz = n[0] * fy - n[1] * fx, va = v[0] * fx + v[1] * fy + v[2] * fz;
    // боковая сила у земли передаётся через верхнюю и нижнюю шаровые по правилу рычага, скорость берётся в той же точке
    const int uu = wn[i * 4 + 3] * 3, dd = A[wn[i * 4 + 2]] * 3; f su = 0, sd = 0; for (int k = 0; k < 3; k++) { su += (S.p[uu + k] - p[k]) * n[k]; sd += (S.p[dd + k] - p[k]) * n[k]; }
    const f wd = su - sd > 0.15 ? cl((su + h) / (su - sd), 0, 2.2) : 0.5, wu = 1 - wd, vs = (S.v[dd] * wd + S.v[uu] * wu) * sx + (S.v[dd + 1] * wd + S.v[uu + 1] * wu) * sy + (S.v[dd + 2] * wd + S.v[uu + 2] * wu) * sz;
    const f mu = w[5] * cl(1.08 - 0.08 * N / w[10], 0.72, 1.08), den = mx(ab(va), 3), kap = (om * R - va) / den, tnn = vs / den; const bool loose = w[15] > 0;
    if (in[0] && w[4] > 0 && kap < -0.13 && ab(va) > 4 && !in[7] && !(in[1] && i > 1)) Tb *= 0.15;
    if (in[0] && !in[7] && kap > w[20]) drv *= 0.25;
    const f r1 = kap / w[6], r2 = tnn / w[7], rho = sq(r1 * r1 + r2 * r2), g = mu * N * (rho < 1e-6 ? 2 : (rho < 1 ? rho * (2 - rho) : mx(loose ? 0.95 : 0.8, 1 - (rho - 1) * 0.05)) / rho);
    const f Kx = mn(g / (w[6] * den), 0.5 / (dt * (im[a / 3] + im[b / 3]) / 4)), DD = I + dt * Kx * R * R; om = (I * om + dt * (drv + Kx * R * va)) / DD; const f bk = Tb * dt / DD; om = ab(om) < bk ? 0 : om - (om < 0 ? -bk : bk); S.om[i] = om; S.ang[i] += om * dt;
    const f Fl = cl(Kx * (om * R - va), -mu * N, mu * N) - cl(va * 4, -1, 1) * w[8] * N, cs2 = mn(g / (w[7] * den), 0.5 / (dt * (wd * wd * im[dd / 3] + wu * wu * im[uu / 3]))), Fs = -cs2 * vs; w[17] = mx(0, rho - 0.9) * mn(1, sq((om * R - va) * (om * R - va) + vs * vs) / 5);
    const f x = n[0] * N + fx * Fl, y = n[1] * N + fy * Fl, z = n[2] * N + fz * Fl; push(a / 3, x / 2, y / 2, z / 2); push(b / 3, x / 2, y / 2, z / 2);
    push(dd / 3, sx * Fs * wd, sy * Fs * wd, sz * Fs * wd); push(uu / 3, sx * Fs * wu, sy * Fs * wu, sz * Fs * wu);
    const f T = Fl * h / in[8] / 2; for (int k = 0; k < 2; k++) { push(ref[k], up[0] * T, up[1] * T, up[2] * T); push(ref[2 + k], -up[0] * T, -up[1] * T, -up[2] * T); } // момент от продольной силы: приседание и клевок
  }
}
static void hit(f J, f v, const f *p) { out[0] += J; if (v > out[1]) out[1] = v; out[2] += p[0] * J; out[3] += p[1] * J; out[4] += p[2] * J; }
static void scrape(f tv, const f *p) { if (tv > out[5]) { out[5] = tv; for (int k = 0; k < 3; k++) out[12 + k] = p[k]; } }
static inline void rub(int i, f x) { if (S.wear[i] < 1) S.wear[i] += x; } // краска стирается работой трения и сильным нажимом
// BX: x z cos sin hx hz y0 y1 | r (столб) , динамика 1/0, 1/масса, 1/инерция. S.box: x z yaw vx vz wy crush[4]
struct Hit { int n; int i[3]; f w[3]; }; // точка касания: узел или точка треугольника
static void broad(f T) { // раз в 1/120 с: какие треугольники рядом со столбами, углами и чужими узлами
  const int n = cfg[0], nt = cfg[4]; const f *o = S.p + ref[0] * 3; cn = pn = 0;
  for (int k = 0; k < cfg[3] && nt; k++) { const f *b = BX + k * 12, *q = S.box + k * 10; const bool post = b[8] > 0, dyn = b[9] > 0; const f h0 = b[4] - (dyn ? q[8] : 0), h1 = b[4] - (dyn ? q[9] : 0), z0 = b[5] - (dyn ? q[6] : 0), z1 = b[5] - (dyn ? q[7] : 0);
    for (int g = 0; g < (post ? 1 : 4); g++) { const f ex = post ? 0 : g & 1 ? h0 : -h1, ez = post ? 0 : g & 2 ? z0 : -z1, wx = q[0] + ex * b[2] + ez * b[3], wz = q[1] - ex * b[3] + ez * b[2], r = (post ? b[8] : 0.02) + 0.05; if ((wx - o[0]) * (wx - o[0]) + (wz - o[2]) * (wz - o[2]) > 64) continue;
      for (int t = 0; t < nt && pn < 1024; t++) { const u16 *c = tn + t * 3; const f *p0 = S.p + c[0] * 3, *p1 = S.p + c[1] * 3, *p2 = S.p + c[2] * 3; const f m = r + T * sq(S.v[c[0] * 3] * S.v[c[0] * 3] + S.v[c[0] * 3 + 2] * S.v[c[0] * 3 + 2]) + ab(q[3]) * T + ab(q[4]) * T;
        if (mn(p0[0], mn(p1[0], p2[0])) - m > wx || mx(p0[0], mx(p1[0], p2[0])) + m < wx || mn(p0[2], mn(p1[2], p2[2])) - m > wz || mx(p0[2], mx(p1[2], p2[2])) + m < wz) continue; const f y = (p0[1] + p1[1] + p2[1]) / 3; if (y < b[6] || y > b[7]) continue;
        const f ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2], vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2], nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, nh = sq(nx * nx + nz * nz); if (nh < 0.35 * ab(ny) || nh < 1e-7) continue;
        const f d = (wx - (p0[0] + p1[0] + p2[0]) / 3) * nx + (wz - (p0[2] + p1[2] + p2[2]) / 3) * nz; pk[pn] = k; pt[pn] = t; ps[pn] = d < 0 ? -1 : 1; pcx[pn] = ex; pcz[pn++] = ez; } } }
  if (!S.hurt || !nt) return; // целая машина сама себя не задевает
  static int head[24 * 12 * 40], nxt[MT * 12]; static u16 val[MT * 12]; int used = 0; const f c = 0.25, X0 = o[0] - 3, Y0 = o[1] - 1, Z0 = o[2] - 5; __builtin_memset(head, -1, sizeof head);
  for (int t = 0; t < nt; t++) { if (tp[t] == 0xffff || sleep[tn[t * 3]]) continue; int a[3], b[3]; bool far = false; const f lim[3] = { 24, 12, 40 }, org[3] = { X0, Y0, Z0 }; const u16 *q = tn + t * 3; for (int k = 0; k < 3; k++) { const f p0 = S.p[q[0] * 3 + k], p1 = S.p[q[1] * 3 + k], p2 = S.p[q[2] * 3 + k], l = mn(p0, mn(p1, p2)) - 0.04, h = mx(p0, mx(p1, p2)) + 0.04; a[k] = (int)cl((l - org[k]) / c, 0, lim[k] - 1); b[k] = (int)cl((h - org[k]) / c, 0, lim[k] - 1); if (h < org[k] || l > org[k] + lim[k] * c || h - l > 0.9) far = true; } if (far) continue;
    for (int x = a[0]; x <= b[0]; x++) for (int y = a[1]; y <= b[1]; y++) for (int z = a[2]; z <= b[2]; z++) { if (used >= MT * 12) break; const int e = (x * 12 + y) * 40 + z; val[used] = t; nxt[used] = head[e]; head[e] = used++; } }
  for (int i = 0; i < n; i++) { if (sleep[i]) continue; const f *p = S.p + i * 3; const f x = (p[0] - X0) / c, y = (p[1] - Y0) / c, z = (p[2] - Z0) / c; if (x < 0 || y < 0 || z < 0 || x >= 24 || y >= 12 || z >= 40) continue;
    for (int e = head[((int)x * 12 + (int)y) * 40 + (int)z]; e >= 0; e = nxt[e]) { const int t = val[e]; if (tp[t] == np[i] || cn >= MC || (nw[i] && nw[i] == nw[tn[t * 3]])) continue; const u16 *q = tn + t * 3; if ((adj[(i * MN + q[0]) >> 3] >> (q[0] & 7) | adj[(i * MN + q[1]) >> 3] >> (q[1] & 7) | adj[(i * MN + q[2]) >> 3] >> (q[2] & 7)) & 1) continue;
      const f *a = S.p + q[0] * 3, *b = S.p + q[1] * 3, *d = S.p + q[2] * 3; f u[3], v[3], w[3]; for (int k = 0; k < 3; k++) { u[k] = b[k] - a[k]; v[k] = d[k] - a[k]; w[k] = p[k] - a[k]; } const f nx = u[1] * v[2] - u[2] * v[1], ny = u[2] * v[0] - u[0] * v[2], nz = u[0] * v[1] - u[1] * v[0], ds = w[0] * nx + w[1] * ny + w[2] * nz, nl = sq(nx * nx + ny * ny + nz * nz); if (nl < 1e-6 || ab(ds) > nl * 0.2) continue; ca[cn] = i; ct[cn] = t; cs[cn++] = ds < 0 ? -1 : 1; } }
}
static void selfHit() { // детали упираются друг в друга: капот в мотор, крыло в колесо
  for (int k = 0; k < cn; k++) {
    const int i = ca[k]; const u16 *q = tn + ct[k] * 3; const f *p = S.p + i * 3, *a = S.p + q[0] * 3, *b = S.p + q[1] * 3, *c = S.p + q[2] * 3; f u[3], v[3], w[3]; for (int j = 0; j < 3; j++) { u[j] = b[j] - a[j]; v[j] = c[j] - a[j]; w[j] = p[j] - a[j]; }
    f n[3] = { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] }; const f n2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2]; if (n2 < 1e-9) continue; const f il = cs[k] / sq(n2), d = (w[0] * n[0] + w[1] * n[1] + w[2] * n[2]) * il; if (d > 0.004 || d < -0.12) continue;
    const f b2 = ((u[1] * w[2] - u[2] * w[1]) * n[0] + (u[2] * w[0] - u[0] * w[2]) * n[1] + (u[0] * w[1] - u[1] * w[0]) * n[2]) / n2, b1 = ((w[1] * v[2] - w[2] * v[1]) * n[0] + (w[2] * v[0] - w[0] * v[2]) * n[1] + (w[0] * v[1] - w[1] * v[0]) * n[2]) / n2, b0 = 1 - b1 - b2; if (b0 < 0 || b1 < 0 || b2 < 0) continue;
    f *vi = S.v + i * 3, *va = S.v + q[0] * 3, *vb = S.v + q[1] * 3, *vc = S.v + q[2] * 3, r[3]; for (int j = 0; j < 3; j++) { n[j] *= il; r[j] = vi[j] - va[j] * b0 - vb[j] * b1 - vc[j] * b2; }
    const f vn = r[0] * n[0] + r[1] * n[1] + r[2] * n[2], m = im[i] + b0 * b0 * im[q[0]] + b1 * b1 * im[q[1]] + b2 * b2 * im[q[2]], J = (mn(-d * 40, 0.8) - vn) / m; if (J <= 0) continue; f t2 = 0; for (int j = 0; j < 3; j++) { r[j] -= vn * n[j]; t2 += r[j] * r[j]; } const f tv = sq(t2), Jt = tv > 1e-6 ? mn(0.3 * J, tv / m) / tv : 0;
    for (int j = 0; j < 3; j++) { const f g = n[j] * J - r[j] * Jt; vi[j] += g * im[i]; va[j] -= g * b0 * im[q[0]]; vb[j] -= g * b1 * im[q[1]]; vc[j] -= g * b2 * im[q[2]]; } if (vn < -2) { rub(i, -vn * 0.004); rub(q[0], -vn * 0.002); }
    const int wi = nw[i] ? nw[i] : nw[q[0]]; if (wi && wi < 5) wh[(wi - 1) * 24 + 23] += J; // смятое крыло тормозит колесо
  }
}
static void solve(f dt) {
  const int n = cfg[0], nb = cfg[3];
  for (int i = 0; i < n; i++) { // земля; шину надетого колеса держит пятно контакта
    if (sleep[i] || (nw[i] && !S.off[nw[i] - 1])) continue; const f *g = G + i * 4; f *v = S.v + i * 3, *p = S.p + i * 3; const f pen = g[3] + 0.015 - (p[0] * g[0] + p[1] * g[1] + p[2] * g[2]); if (pen <= 0 || pen > 1.5) continue;
    const f vn = v[0] * g[0] + v[1] * g[1] + v[2] * g[2], want = mn(pen * 60, 1.5), j = want - vn; if (j <= 0) continue;
    const f tx = v[0] - vn * g[0], ty_ = v[1] - vn * g[1], tz = v[2] - vn * g[2], tv = sq(tx * tx + ty_ * ty_ + tz * tz), q = tv > 1e-6 ? mn(fr[i] * j / tv, 1) : 0;
    v[0] += g[0] * j - tx * q; v[1] += g[1] * j - ty_ * q; v[2] += g[2] * j - tz * q; if (tv > 4) { scrape(tv, p); rub(i, j * tv * 0.002); } if (vn < -1.5) { hit(-vn / im[i], -vn, p); rub(i, -vn * 0.02); }
  }
  for (int k = 0; k < nb; k++) {
    f *b = BX + k * 12, *q = S.box + k * 10; const bool dyn = b[9] > 0; const f C = b[2], Sn = b[3], h0 = b[4] - (dyn ? q[8] : 0), h1 = b[4] - (dyn ? q[9] : 0), z0 = b[5] - (dyn ? q[6] : 0), z1 = b[5] - (dyn ? q[7] : 0); // стенки: +x -x +z -z
    f need[4] = { 0, 0, 0, 0 };
    for (int pass = 0; pass < (dyn ? 2 : 1); pass++) {
      f sc[4]; for (int e = 0; e < 4; e++) { const f cr = q[e < 2 ? 8 + e : 4 + e], lim = (e < 2 ? 160e3 : 210e3) * (1 + 5 * cr) * dt; sc[e] = need[e] > lim && cr < (e < 2 ? 0.45 : 0.95) ? lim / need[e] : 1; }
      if (dyn && pass) for (int e = 0; e < 4; e++) if (sc[e] < 1) q[e < 2 ? 8 + e : 4 + e] += out[8 + e] * dt * (1 - sc[e]);
      for (int e = 0; e < 4; e++) out[8 + e] = 0;
      auto con = [&](f lx, f lz, f nx, f nz, f pen, int e, const Hit &c, const f *p) { // нормаль в осях преграды
        const f wx = nx * C + nz * Sn, wz = -nx * Sn + nz * C; f m = 0, vx = 0, vy = 0, vz = 0; for (int a = 0; a < c.n; a++) { const f *v = S.v + c.i[a] * 3; m += c.w[a] * c.w[a] * im[c.i[a]]; vx += v[0] * c.w[a]; vy += v[1] * c.w[a]; vz += v[2] * c.w[a]; }
        const f rx = p[0] - q[0], rz = p[2] - q[1]; if (dyn) { vx -= q[3] + q[5] * rz; vz -= q[4] - q[5] * rx; }
        const f vn = vx * wx + vz * wz, rn = dyn ? rz * wx - rx * wz : 0, im2 = dyn ? b[10] + rn * rn * b[11] : 0; f J = (mn(pen * 60, 1.5) - vn) / (m + im2); if (J <= 0) return;
        if (dyn && !pass) { need[e] += J; if (-vn > out[8 + e]) out[8 + e] = -vn; return; } J *= dyn ? sc[e] : 1;
        const f tx = vx - vn * wx, tz = vz - vn * wz, tv = sq(tx * tx + vy * vy + tz * tz), Jt = tv > 1e-6 ? mn(0.45 * J, tv / (m + im2)) / tv : 0, jx = wx * J - tx * Jt, jy = -vy * Jt, jz = wz * J - tz * Jt;
        for (int a = 0; a < c.n; a++) { const int i = c.i[a]; f *v = S.v + i * 3; const f u = c.w[a] * im[i]; v[0] += jx * u; v[1] += jy * u; v[2] += jz * u; rub(i, c.w[a] * (tv * mn(-vn > 0 ? -vn : 0, 3) * 0.004 + (vn < -2 ? -vn * 0.02 : 0))); if (nw[i] && nw[i] < 5 && -vn > wh[(nw[i] - 1) * 24 + 19]) wh[(nw[i] - 1) * 24 + 19] = -vn; }
        if (dyn) { q[3] -= jx * b[10]; q[4] -= jz * b[10]; q[5] -= (rz * jx - rx * jz) * b[11]; } if (vn < -0.8) hit(J, -vn, p); else if (tv > 3) scrape(tv, p);
      };
      if (b[8] <= 0) for (int i = 0; i < n; i++) { // узел внутри коробки
        f *p = S.p + i * 3; if (p[1] <= b[6] || p[1] >= b[7]) continue; const f dx = p[0] - q[0], dz = p[2] - q[1], lx = dx * C - dz * Sn, lz = dx * Sn + dz * C;
        const f a0 = h0 - lx, a1 = h1 + lx, a2 = z0 - lz, a3 = z1 + lz; if (a0 <= 0 || a1 <= 0 || a2 <= 0 || a3 <= 0 || sleep[i]) continue;
        int e = 0; f d = a0; if (a1 < d) d = a1, e = 1; if (a2 < d) d = a2, e = 2; if (a3 < d) d = a3, e = 3; const f top = b[7] - p[1];
        if (top < d && top < 0.3) { f *v = S.v + i * 3; if (v[1] < 0) v[1] = 0; p[1] += top * 0.1; continue; }
        con(lx, lz, e == 0 ? 1 : e == 1 ? -1 : 0, e == 2 ? 1 : e == 3 ? -1 : 0, d, e, { 1, { i }, { 1 } }, p);
      }
      for (int j = 0; j < pn; j++) { // столбы и углы преград против треугольников кузова
        if (pk[j] != k) continue; const u16 *t = tn + pt[j] * 3; const f *a = S.p + t[0] * 3, *b1 = S.p + t[1] * 3, *c = S.p + t[2] * 3, wx = q[0] + pcx[j] * C + pcz[j] * Sn, wz = q[1] - pcx[j] * Sn + pcz[j] * C, r = b[8] > 0 ? b[8] : 0.02;
        const f ux = b1[0] - a[0], uy = b1[1] - a[1], uz = b1[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2]; f nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx; const f nl2 = nx * nx + ny * ny + nz * nz, nh = sq(nx * nx + nz * nz); if (nh < 1e-7) continue; const f hx = nx / nh * ps[j], hz = nz / nh * ps[j];
        const f p[3] = { wx - hx * r, (a[1] + b1[1] + c[1]) / 3, wz - hz * r }, w0 = p[0] - a[0], w1 = p[1] - a[1], w2 = p[2] - a[2], d = (w0 * nx + w1 * ny + w2 * nz) * ps[j] / nh; if (d >= 0 || d < -0.4) continue; // точка столба, обращённая к кузову, зашла за металл
        const f t2 = ((uy * w2 - uz * w1) * nx + (uz * w0 - ux * w2) * ny + (ux * w1 - uy * w0) * nz) / nl2, t1 = ((w1 * vz - w2 * vy) * nx + (w2 * vx - w0 * vz) * ny + (w0 * vy - w1 * vx) * nz) / nl2, t0_ = 1 - t1 - t2; if (t0_ < 0 || t1 < 0 || t2 < 0) continue;
        const f lnx = -(hx * C - hz * Sn), lnz = -(hx * Sn + hz * C); con(0, 0, lnx, lnz, mn(-d, 0.05), ab(lnx) > ab(lnz) ? (lnx > 0 ? 0 : 1) : (lnz > 0 ? 2 : 3), { 3, { t[0], t[1], t[2] }, { t0_, t1, t2 } }, p);
      }
    }
    if (dyn) { q[0] += q[3] * dt; q[1] += q[4] * dt; const f a = q[5] * dt; q[2] += a; const f c3 = b[2] - b[3] * a, s3 = b[3] + b[2] * a, l = 1 / sq(c3 * c3 + s3 * s3); b[2] = c3 * l; b[3] = s3 * l; }
  }
}
EX(init) void init() { // после загрузки новой машины
  const int m = cfg[2]; for (int i = 0; i < m; i++) iL[i] = 1 / L0[i]; __builtin_memset(adj, 0, sizeof adj); for (int i = 0; i < MP; i++) pm0[i] = 0;
  for (int i = 0; i < m; i++) { const int a = A[i], b = B[i]; if (a == b) continue; adj[(a * MN + b) >> 3] |= 1 << (b & 7); adj[(b * MN + a) >> 3] |= 1 << (a & 7); if (np[a] != np[b]) { pm0[np[a]]++; pm0[np[b]]++; } }
}
EX(rest) void rest() { for (int i = 0; i < cfg[0] * 3; i += 3) for (int k = 0; k < 3; k++) P4[i / 3 * 4 + k] = S.p[i + k] - S.p[ref[0] * 3 + k]; for (int i = 0; i < cfg[5]; i++) { f a[3], b[3], e[3], l; const int *t = tr + i * 4; t0[i] = S.ph[i] = angle(P4 + t[0] * 4, P4 + t[1] * 4, P4 + t[2] * 4, P4 + t[3] * 4, a, b, e, l); ta[i] = mn(a[0] * a[0] + a[1] * a[1] + a[2] * a[2], b[0] * b[0] + b[1] * b[1] + b[2] * b[2]) / (l * l); } }
EX(stats) void stats() { // по деталям: средняя остаточная деформация, доля лопнувших балок, уцелевшие крепления
  static s c[MP]; const int m = cfg[2]; for (int i = 0; i < MP; i++) pd[i] = pb[i] = pm[i] = c[i] = 0;
  for (int i = 0; i < m; i++) { const int a = A[i], b = B[i], p = bp[i]; if (a == b) continue; c[p]++; if (S.broken[i]) { pb[p]++; continue; } const s e = S.L[i] * iL[i] - 1; pd[p] += e < 0 ? -e : e; if (np[a] != np[b]) { pm[np[a]]++; pm[np[b]]++; } }
  for (int i = 0; i < MP; i++) if (c[i]) { pd[i] /= c[i]; pb[i] /= c[i]; }
}
EX(count) int count() { int n = 0; for (int i = 0; i < cfg[2]; i++) n += S.broken[i] && A[i] != B[i]; return n; }
EX(lose) void lose(int i) { // колесо отлетело: дальше оно катится само, кольцом узлов с набранным вращением
  if (S.off[i]) return; S.off[i] = 1; const int a = wn[i * 4] * 3, b = wn[i * 4 + 1] * 3; f x[3], c[3], l = 0; for (int k = 0; k < 3; k++) { x[k] = (S.p[b + k] - S.p[a + k]) * (i & 1 ? -1 : 1); c[k] = (S.p[a + k] + S.p[b + k]) / 2; l += x[k] * x[k]; } l = S.om[i] / mx(1e-6, sq(l)); for (int k = 0; k < 3; k++) x[k] *= l;
  for (int j = 0; j < cfg[0]; j++) if (nw[j] == i + 1) { const f *p = S.p + j * 3; f *v = S.v + j * 3, r[3] = { p[0] - c[0], p[1] - c[1], p[2] - c[2] }; v[0] += x[1] * r[2] - x[2] * r[1]; v[1] += x[2] * r[0] - x[0] * r[2]; v[2] += x[0] * r[1] - x[1] * r[0]; }
}
EX(step) void step(int steps, f dt) {
  const int n = cfg[0], nr = cfg[1]; for (int k = 0; k < 7; k++) out[k] = 0; const f T = steps * dt; const f *o = S.p + ref[0] * 3; const f *vo = S.v + ref[0] * 3; const bool drive = vo[0] * vo[0] + vo[2] * vo[2] > 0.3;
  // оторванная деталь, которая легла и замерла, не считается, пока рядом не проедет машина
  for (int i = 0; i < cfg[6]; i++) out[31] = 0; static f sp[MP]; for (int i = 0; i < cfg[6]; i++) sp[i] = pm0[i] > 0 && pm[i] == 0 ? 0 : 1e9; for (int i = 0; i < n; i++) { const f *v = S.v + i * 3, *p = S.p + i * 3; const int q = np[i]; const f dx = p[0] - o[0], dz = p[2] - o[2]; sp[q] = mx(sp[q], v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); if (drive && dx * dx + dz * dz < 25) sp[q] = 1e9; }
  for (int i = 0; i < cfg[6]; i++) S.idle[i] = sp[i] < 0.02 ? (S.idle[i] < 60 ? S.idle[i] + 1 : 60) : 0;
  for (int i = 0; i < n; i++) if ((sleep[i] = S.idle[np[i]] >= 60)) S.v[i * 3] = S.v[i * 3 + 1] = S.v[i * 3 + 2] = 0;
  for (int i = 0; i < nr; i += 4) { u8 all = 1; for (int c = i; c < i + 4; c++) { ((int *)M)[c] = S.broken[c] ? 0 : -1; all &= S.broken[c] | (sleep[A[c]] & sleep[B[c]]); } skip[i >> 2] = all; }
  broad(T); f org[3] = { o[0], o[1], o[2] }; for (int i = 0; i < 4; i++) wh[i * 24 + 19] = 0;
  for (int it = 0; it < steps; it++) {
    f up[3], fw[3], lf[3]; for (int k = 0; k < 3; k++) { fw[k] = S.p[ref[0] * 3 + k] + S.p[ref[1] * 3 + k] - S.p[ref[2] * 3 + k] - S.p[ref[3] * 3 + k]; lf[k] = S.p[ref[0] * 3 + k] - S.p[ref[1] * 3 + k] + S.p[ref[2] * 3 + k] - S.p[ref[3] * 3 + k]; }
    up[0] = fw[1] * lf[2] - fw[2] * lf[1]; up[1] = fw[2] * lf[0] - fw[0] * lf[2]; up[2] = fw[0] * lf[1] - fw[1] * lf[0]; const f ul = 1 / mx(1e-9, sq(up[0] * up[0] + up[1] * up[1] + up[2] * up[2])); for (int k = 0; k < 3; k++) up[k] *= ul;
    for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) { P4[i * 4 + k] = S.p[i * 3 + k] - org[k]; V4[i * 4 + k] = S.v[i * 3 + k]; }
    __builtin_memset(F4, 0, n * 16); beams(); torsion(); wheels(dt, up);
    for (int a = 0; a < 2; a++) { // стабилизатор: разница хода левой и правой стойки
      const int l = wn[a * 8 + 2], r = wn[a * 8 + 6]; f e[2], u[2][3]; if (S.broken[l] || S.broken[r] || S.off[a * 2] || S.off[a * 2 + 1]) continue;
      for (int k = 0; k < 2; k++) { const int b = k ? r : l, i = A[b] * 3, j = B[b] * 3; f q = 0; for (int c = 0; c < 3; c++) { u[k][c] = S.p[j + c] - S.p[i + c]; q += u[k][c] * u[k][c]; } q = sq(q); e[k] = q - L0[b]; for (int c = 0; c < 3; c++) u[k][c] /= q; wh[(a * 2 + k) * 24 + 18] = -e[k]; }
      const f q = in[4 + a] * (e[0] - e[1]); for (int k = 0; k < 2; k++) { const int b = k ? r : l; const f x = k ? -q : q; push(A[b], u[k][0] * x, u[k][1] * x, u[k][2] * x); push(B[b], -u[k][0] * x, -u[k][1] * x, -u[k][2] * x); }
    }
    const f *cv = S.v + ref[0] * 3, sp2 = sq(cv[0] * cv[0] + cv[1] * cv[1] + cv[2] * cv[2]), dr = in[2] * sp2 / in[6], dw = in[3] * sp2 * sp2 / in[6];
    // shortcut: воздух тормозит все узлы одинаково, оторванные детали тоже; своя площадь у детали понадобится, если станет заметно
    for (int i = 0; i < n; i++) { if (sleep[i]) continue; f *v = S.v + i * 3; const s *q = F4 + i * 4; for (int k = 0; k < 3; k++) v[k] += (q[k] * im[i] - dr * v[k] - dw * up[k]) * dt; v[1] -= 9.81 * dt; }
    for (int i = 0; i < 4; i++) wh[i * 24 + 23] = 0; if (cn) selfHit(); for (int i = 0; i < 4; i++) wh[i * 24 + 22] = mn(4000, wh[i * 24 + 23] / dt * 0.25 * wh[i * 24]); solve(dt);
    for (int i = 0; i < n * 3; i++) S.p[i] += S.v[i] * dt;
  }
  f m = 0; for (int i = 0; i < n * 3; i++) m = mx(m, ab(S.v[i])); out[6] = m; // самый быстрый узел: по нему машина засыпает
}
// ---------- рисование: вершины следуют за узлами. mem: базовые точки, нормали, узлы, веса, результат, износ
EX(skin) int skin(int nv, int nn, const s *D, const s *R, const u16 *nb, const s *inv, const s *bp_, const s *bn, const u16 *ix, const s *w, s *op, s *on, s *od, const s *wear, const u8 *hide, s *last, s *mat, s lim) {
  static u8 dirty[MN]; static s st[MN]; int any = 0;
  for (int i = 0; i < nn; i++) { dirty[i] = 0; for (int k = 0; k < 3; k++) if (__builtin_fabsf(D[i * 3 + k] - last[i * 4 + k]) > 0.004f) dirty[i] = 1; if (last[i * 4 + 3] != hide[i]) dirty[i] = 1; any |= dirty[i]; } if (!any) return 0;
  for (int i = 0; i < nn; i++) if (dirty[i]) { for (int k = 0; k < 3; k++) last[i * 4 + k] = D[i * 3 + k]; last[i * 4 + 3] = hide[i]; }
  static u8 d2[MN]; for (int i = 0; i < nn; i++) d2[i] = dirty[i] | dirty[nb[i * 2]] | dirty[nb[i * 2 + 1]];
  for (int i = 0; i < nn; i++) { // местная рамка узла из двух соседей: куда повернулся и растянулся металл
    const int j = nb[i * 2], k = nb[i * 2 + 1]; s *m = mat + i * 9; st[i] = 0; if (j == i) { for (int c = 0; c < 9; c++) m[c] = c % 4 == 0; continue; } s e[3][3], len = 0; const s *I = inv + i * 9;
    for (int a = 0; a < 2; a++) { const int q = a ? k : j; s l0 = 0, l1 = 0; for (int c = 0; c < 3; c++) { const s r = R[q * 3 + c] - R[i * 3 + c]; e[a][c] = r + last[q * 4 + c] - last[i * 4 + c]; l0 += r * r; l1 += e[a][c] * e[a][c]; } l0 = __builtin_sqrtf(l0); l1 = __builtin_sqrtf(l1); s x = l1 / l0; len += __builtin_fabsf(x - 1); if (x > 1.35f || x < 0.5f) { x = (x > 1 ? 1.35f : 0.5f) / x; for (int c = 0; c < 3; c++) e[a][c] *= x; } }
    e[2][0] = e[0][1] * e[1][2] - e[0][2] * e[1][1]; e[2][1] = e[0][2] * e[1][0] - e[0][0] * e[1][2]; e[2][2] = e[0][0] * e[1][1] - e[0][1] * e[1][0]; const s l = 1 / (__builtin_sqrtf(e[2][0] * e[2][0] + e[2][1] * e[2][1] + e[2][2] * e[2][2]) + 1e-9f); for (int c = 0; c < 3; c++) e[2][c] *= l;
    st[i] = len > 0.8f ? 0.8f : len < 0.03f ? 0 : len; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) m[r * 3 + c] = e[0][r] * I[c] + e[1][r] * I[3 + c] + e[2][r] * I[6 + c];
  }
  for (int t = 0; t < nv; t += 3) {
    bool go = false, gone = false; for (int a = 0; a < 9; a++) { const int q = ix[t * 3 + a]; go |= d2[q]; gone |= hide[q]; } if (!go) continue;
    for (int v = t; v < t + 3; v++) {
      const s *b = bp_ + v * 3, *n = bn + v * 3; s p[3] = { 0, 0, 0 }, u[3] = { 0, 0, 0 }, e = 0, we = 0; for (int k = 0; k < 3; k++) { const int q = ix[v * 3 + k]; const s g = w[v * 3 + k], *m = mat + q * 9, *r = R + q * 3, *L = last + q * 4; const s dx = b[0] - r[0], dy = b[1] - r[1], dz = b[2] - r[2]; for (int c = 0; c < 3; c++) { p[c] += g * (r[c] + L[c] + m[c * 3] * dx + m[c * 3 + 1] * dy + m[c * 3 + 2] * dz); u[c] += g * (m[c * 3] * n[0] + m[c * 3 + 1] * n[1] + m[c * 3 + 2] * n[2]); } e += g * st[q]; we += g * wear[q]; if (lim > 0 && L[0] * L[0] + L[1] * L[1] + L[2] * L[2] > lim * lim) gone = true; }
      const s l = 1 / (__builtin_sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]) + 1e-9f), a1 = b[0] * 23 + b[2] * 17, a2 = b[1] * 29 - b[2] * 11; auto tri = [](s x) { x *= 0.159155f; x -= __builtin_floorf(x); return x < 0.5f ? 4 * x - 1 : 3 - 4 * x; }; const s j = tri(a1) * tri(a2) * 0.075f * e; // мелкие складки растут вместе с растяжением и сжатием листа
      for (int c = 0; c < 3; c++) { u[c] *= l; op[v * 3 + c] = p[c] + u[c] * j; on[v * 3 + c] = u[c]; } od[v * 2] = e; od[v * 2 + 1] = we;
    }
    s *a = op + t * 3, mxr = 0; for (int k = 0; k < 3 && !gone; k++) { const int x = k * 3, y = (k + 1) % 3 * 3; const s *b = bp_ + t * 3; s l0 = 0, l1 = 0; for (int c = 0; c < 3; c++) { l0 += (b[x + c] - b[y + c]) * (b[x + c] - b[y + c]); l1 += (a[x + c] - a[y + c]) * (a[x + c] - a[y + c]); } if (l1 > l0 * 3.2f + 0.0009f) gone = true; mxr = mxr > l1 ? mxr : l1; } // разрыв: полигон не тянется, а исчезает
    if (gone) { for (int c = 3; c < 9; c++) a[c] = a[c % 3]; continue; }
    const s f_ = od[t * 2] > 0.05f ? (od[t * 2] * 2.5f > 0.8f ? 0.8f : od[t * 2] * 2.5f) : 0; if (f_ > 0) { s x[3], y[3]; for (int c = 0; c < 3; c++) { x[c] = a[3 + c] - a[c]; y[c] = a[6 + c] - a[c]; } s n[3] = { x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0] }; const s l = 1 / (__builtin_sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) + 1e-12f); for (int k = 0; k < 9; k++) on[t * 3 + k] += (n[k % 3] * l - on[t * 3 + k]) * f_; } // мятый металл получает грани
  }
  return 1;
}
