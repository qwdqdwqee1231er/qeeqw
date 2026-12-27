// Мягкое тело: узлы с массой и балки между ними, 2400 шагов в секунду. Собирается clang в WebAssembly.
// Координаты мира: X влево, Y вверх, Z вперёд. Балка: упругость, вязкость, предел текучести (deform), упрочнение, разрыв (strength).
typedef double f;
enum { MN = 128, MB = 896, MG = 32, MX = 24, MS = 96 };
struct State { f p[MN * 3], v[MN * 3], om[4], ang[4], L[MB]; f box[MX * 10]; unsigned char broken[MB], group[MG]; } S; // всё, что нужно для перемотки
static f F[MN * 3], im[MN], fr[MN], G[MN * 4];                       // силы, 1/масса, трение, плоскость земли под узлом
static f K[MB], D[MB], Y[MB], U[MB], L0[MB], hy[MB], lo[MB], hi[MB];  // жёсткость, вязкость, текучесть, разрыв, длина, гидравлика, пределы хода
static int A[MB], B[MB], bg[MB], ty[MB], sg[MS * 2], cfg[16];         // cfg: узлы, балки, коробки, отрезки обшивки
static f wh[4 * 24], BX[MX * 12], out[32], in[16];
static int wn[4 * 4], ref[8];
#define EX(n) extern "C" __attribute__((export_name(#n)))
EX(ptr) void *ptr(int i) { void *t[] = { &S, im, fr, G, K, D, Y, U, L0, hy, lo, hi, A, B, bg, ty, sg, cfg, wh, BX, out, in, wn, ref }; return t[i]; }
EX(size) int size() { return sizeof(State); }
static inline f sq(f x) { return __builtin_sqrt(x); }
static inline f ab(f x) { return x < 0 ? -x : x; }
static inline f mn(f a, f b) { return a < b ? a : b; }
static inline f mx(f a, f b) { return a > b ? a : b; }
static inline f cl(f x, f a, f b) { return x < a ? a : x > b ? b : x; }
static void beams() {
  const int n = cfg[1]; const f hard = 2.5;
  for (int i = 0; i < n; i++) {
    if (S.broken[i]) continue;
    const int a = A[i] * 3, b = B[i] * 3; const f dx = S.p[b] - S.p[a], dy = S.p[b + 1] - S.p[a + 1], dz = S.p[b + 2] - S.p[a + 2];
    const f l = sq(dx * dx + dy * dy + dz * dz), il = l > 1e-6 ? 1 / l : 0, ux = dx * il, uy = dy * il, uz = dz * il;
    const f vr = (S.v[b] - S.v[a]) * ux + (S.v[b + 1] - S.v[a + 1]) * uy + (S.v[b + 2] - S.v[a + 2]) * uz;
    f e = l - S.L[i] - hy[i], q = K[i] * e;
    if (ty[i] == 1 && q > 0) continue;                                 // опора работает только на сжатие
    if (ty[i] == 2) { if (l > hi[i]) q += (l - hi[i]) * K[i] * 12; else if (l < lo[i]) q += (l - lo[i]) * K[i] * 12; if (ab(q) > U[i]) { S.broken[i] = 1; continue; } }
    else {
      const f y = Y[i] * (1 + hard * ab(S.L[i] / L0[i] - 1));          // металл упрочняется по мере смятия
      if (q > U[i] && q >= y) { S.broken[i] = 1; if (bg[i]) S.group[bg[i]] = 1; continue; }
      if (bg[i] && S.L[i] < L0[i] * 0.35) { S.broken[i] = 1; S.group[bg[i]] = 1; continue; } // раздавленное крепление лопается
      if (ab(q) > y) { const f s = q > 0 ? y : -y; S.L[i] = mx(l - hy[i] - s / K[i], L0[i] * 0.12); q = s; }
    }
    const f w = q + D[i] * vr, x = ux * w, yy = uy * w, z = uz * w;
    F[a] += x; F[a + 1] += yy; F[a + 2] += z; F[b] -= x; F[b + 1] -= yy; F[b + 2] -= z;
  }
}
static void push(int a, f x, f y, f z) { a *= 3; F[a] += x; F[a + 1] += y; F[a + 2] += z; }
// in: 0 помощь водителю, 1 ручник, 2 сопротивление на м/с, 3 прижим, 4 стабилизатор перед, 5 зад, 6 масса, 7 задняя передача
// wh на колесо: 0 радиус, 1 жёсткость шины, 2 вязкость, 3 момент привода, 4 момент тормоза, 5 сцепление, 6 kp, 7 ap, 8 качение, 9 инерция, 10 N0, 11..14 плоскость, 15 рыхлый; выход 16 нагрузка, 17 скольжение, 18 ход, 19 rho
static void wheels(f dt, const f *up, const f *fw) {
  for (int i = 0; i < 4; i++) {
    f *w = wh + i * 24; const int a = wn[i * 4] * 3, b = wn[i * 4 + 1] * 3; f p[3], v[3], ax[3]; w[16] = w[17] = w[19] = 0;
    for (int k = 0; k < 3; k++) { p[k] = (S.p[a + k] + S.p[b + k]) / 2; v[k] = (S.v[a + k] + S.v[b + k]) / 2; ax[k] = (S.p[b + k] - S.p[a + k]) * (i & 1 ? -1 : 1); }
    const f al = 1 / mx(1e-6, sq(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2])); for (int k = 0; k < 3; k++) ax[k] *= al;
    const f *n = w + 11, R = w[0]; f om = S.om[i]; const f h = p[0] * n[0] + p[1] * n[1] + p[2] * n[2] - n[3], tilt = ab(ax[0] * n[0] + ax[1] * n[1] + ax[2] * n[2]), Re = R * sq(mx(0.05, 1 - tilt * tilt)), c = Re - h;
    const f I = w[9]; f Tb = w[4], drv = w[3];
    if (c <= 0) { om += drv / I * dt; const f q = Tb / I * dt; om = ab(om) < q ? 0 : om - (om < 0 ? -q : q); S.om[i] = cl(om, -330, 330); S.ang[i] += S.om[i] * dt; continue; }
    const f vn = v[0] * n[0] + v[1] * n[1] + v[2] * n[2]; f N = cl(w[1] * c * (c > 0.09 ? 1 + (c - 0.09) * 40 : 1) - w[2] * vn, 0, w[10] * 14); w[16] = N;
    f fx = ax[1] * n[2] - ax[2] * n[1], fy = ax[2] * n[0] - ax[0] * n[2], fz = ax[0] * n[1] - ax[1] * n[0]; const f fl = 1 / mx(1e-6, sq(fx * fx + fy * fy + fz * fz)); fx *= fl; fy *= fl; fz *= fl;
    const f sx = n[1] * fz - n[2] * fy, sy = n[2] * fx - n[0] * fz, sz = n[0] * fy - n[1] * fx, va = v[0] * fx + v[1] * fy + v[2] * fz;
    // боковая сила у земли передаётся через верхнюю и нижнюю шаровые по правилу рычага, скорость берётся в той же точке
    const int uu = wn[i * 4 + 3] * 3, dd = A[wn[i * 4 + 2]] * 3; f su = 0, sd = 0; for (int k = 0; k < 3; k++) { su += (S.p[uu + k] - p[k]) * n[k]; sd += (S.p[dd + k] - p[k]) * n[k]; }
    const f wd = su - sd > 0.15 ? cl((su + h) / (su - sd), 0, 2.2) : 0.5, wu = 1 - wd, vs = (S.v[dd] * wd + S.v[uu] * wu) * sx + (S.v[dd + 1] * wd + S.v[uu + 1] * wu) * sy + (S.v[dd + 2] * wd + S.v[uu + 2] * wu) * sz;
    const f mu = w[5] * cl(1.08 - 0.08 * N / w[10], 0.72, 1.08), den = mx(ab(va), 3), kap = (om * R - va) / den, tn = vs / den; const bool loose = w[15] > 0;
    if (in[0] && w[4] > 0 && kap < -0.13 && ab(va) > 4 && !in[7] && !(in[1] && i > 1)) Tb *= 0.15;
    if (in[0] && !in[7] && kap > w[20]) drv *= 0.25;
    const f r1 = kap / w[6], r2 = tn / w[7], rho = sq(r1 * r1 + r2 * r2), g = mu * N * (rho < 1e-6 ? 2 : (rho < 1 ? rho * (2 - rho) : mx(loose ? 0.95 : 0.8, 1 - (rho - 1) * 0.05)) / rho);
    const f Kx = mn(g / (w[6] * den), 0.5 / (dt * (im[a / 3] + im[b / 3]) / 4)), DD = I + dt * Kx * R * R; om = (I * om + dt * (drv + Kx * R * va)) / DD; const f bk = Tb * dt / DD; om = ab(om) < bk ? 0 : om - (om < 0 ? -bk : bk); S.om[i] = om; S.ang[i] += om * dt;
    const f Fl = cl(Kx * (om * R - va), -mu * N, mu * N) - cl(va * 4, -1, 1) * w[8] * N, cs = mn(g / (w[7] * den), 1 / (dt * (wd * wd * im[dd / 3] + wu * wu * im[uu / 3]))), Fs = -cs * vs; w[19] = rho; w[17] = mx(0, rho - 0.9) * mn(1, sq((om * R - va) * (om * R - va) + vs * vs) / 5);
    const f x = n[0] * N + fx * Fl, y = n[1] * N + fy * Fl, z = n[2] * N + fz * Fl; push(a / 3, x / 2, y / 2, z / 2); push(b / 3, x / 2, y / 2, z / 2);
    push(dd / 3, sx * Fs * wd, sy * Fs * wd, sz * Fs * wd); push(uu / 3, sx * Fs * wu, sy * Fs * wu, sz * Fs * wu);
    const f T = w[21] > 0 ? Fl * h / in[8] / 2 : 0; for (int k = 0; k < 2; k++) { push(ref[k], up[0] * T, up[1] * T, up[2] * T); push(ref[2 + k], -up[0] * T, -up[1] * T, -up[2] * T); } // момент от продольной силы: приседание и клевок
  }
}
static void hit(f J, f v, const f *p) { out[0] += J; if (v > out[1]) out[1] = v; out[2] += p[0] * J; out[3] += p[1] * J; out[4] += p[2] * J; }
// BX: x z cos sin hx hz y0 y1 | r (столб) , динамика 1/0, 1/масса, 1/инерция. S.box: x z yaw vx vz wy crush[4]
static void solve(f dt, const f *up) {
  const int n = cfg[0], nb = cfg[2], ns = cfg[3];
  for (int i = 0; i < n; i++) { // земля
    const f *g = G + i * 4; f *v = S.v + i * 3, *p = S.p + i * 3; const f pen = g[3] + 0.015 - (p[0] * g[0] + p[1] * g[1] + p[2] * g[2]); if (pen <= 0 || pen > 1.5) continue;
    const f vn = v[0] * g[0] + v[1] * g[1] + v[2] * g[2], want = mn(pen * 60, 1.5), j = want - vn; if (j <= 0) continue;
    const f tx = v[0] - vn * g[0], ty = v[1] - vn * g[1], tz = v[2] - vn * g[2], tv = sq(tx * tx + ty * ty + tz * tz), s = tv > 1e-6 ? mn(fr[i] * j / tv, 1) : 0;
    v[0] += g[0] * j - tx * s; v[1] += g[1] * j - ty * s; v[2] += g[2] * j - tz * s; if (tv > 4 && tv > out[5]) { out[5] = tv; for (int k = 0; k < 3; k++) out[12 + k] = p[k]; } if (vn < -1.5) hit(-vn / im[i], -vn, p);
  }
  for (int k = 0; k < nb; k++) {
    f *b = BX + k * 12, *q = S.box + k * 10; const bool dyn = b[9] > 0; const f c = dyn ? 0 : b[2], s = dyn ? 0 : b[3];
    f C = c, Sn = s; if (dyn) { C = b[2]; Sn = b[3]; }
    const f h0 = b[4] - (dyn ? q[8] : 0), h1 = b[4] - (dyn ? q[9] : 0), z0 = b[5] - (dyn ? q[6] : 0), z1 = b[5] - (dyn ? q[7] : 0); // стенки: +x -x +z -z
    f need[4] = { 0, 0, 0, 0 };
    for (int pass = 0; pass < (dyn ? 2 : 1); pass++) {
      f sc[4]; for (int e = 0; e < 4; e++) { const f cr = q[e < 2 ? 8 + e : 4 + e], lim = (e < 2 ? 160e3 : 210e3) * (1 + 5 * cr) * dt; sc[e] = need[e] > lim && cr < (e < 2 ? 0.45 : 0.95) ? lim / need[e] : 1; }
      if (pass || !dyn) if (dyn) for (int e = 0; e < 4; e++) if (sc[e] < 1) q[e < 2 ? 8 + e : 4 + e] += out[8 + e] * dt * (1 - sc[e]);
      for (int e = 0; e < 4; e++) out[8 + e] = 0;
      auto con = [&](f lx, f lz, f nx, f nz, f pen, int e, int i, int j, f t, const f *p) { // нормаль в осях преграды, узлы i и j с долями 1-t и t
        const f wx = nx * C + nz * Sn, wz = -nx * Sn + nz * C; f *vi = S.v + i * 3, *vj = S.v + j * 3; const f wa = 1 - t, m = wa * wa * im[i] + (j == i ? 0 : t * t * im[j]);
        f vx = vi[0] * wa + vj[0] * t, vy = vi[1] * wa + vj[1] * t, vz = vi[2] * wa + vj[2] * t; if (j == i) { vx = vi[0]; vy = vi[1]; vz = vi[2]; }
        const f rx = p[0] - q[0], rz = p[2] - q[1]; if (dyn) { vx -= q[3] + q[5] * rz; vz -= q[4] - q[5] * rx; }
        const f vn = vx * wx + vz * wz, rn = dyn ? rz * wx - rx * wz : 0, im2 = dyn ? b[10] + rn * rn * b[11] : 0; f J = (mn(pen * 60, 1.5) - vn) / (m + im2); if (J <= 0) return;
        if (dyn && !pass) { need[e] += J; if (-vn > out[8 + e]) out[8 + e] = -vn; return; } J *= dyn ? sc[e] : 1;
        const f tx = vx - vn * wx, tz = vz - vn * wz, tv = sq(tx * tx + vy * vy + tz * tz), Jt = tv > 1e-6 ? mn(0.45 * J, tv / (m + im2)) / tv : 0, jx = wx * J - tx * Jt, jy = -vy * Jt, jz = wz * J - tz * Jt;
        const f u = j == i ? 1 : wa; vi[0] += jx * im[i] * u; vi[1] += jy * im[i] * u; vi[2] += jz * im[i] * u; if (j != i) { vj[0] += jx * im[j] * t; vj[1] += jy * im[j] * t; vj[2] += jz * im[j] * t; }
        if (dyn) { q[3] -= jx * b[10]; q[4] -= jz * b[10]; q[5] -= (rz * jx - rx * jz) * b[11]; } if (vn < -0.8) hit(J, -vn, p); else if (tv > 3 && tv > out[5]) { out[5] = tv; for (int k = 0; k < 3; k++) out[12 + k] = p[k]; }
      };
      if (b[8] <= 0) for (int i = 0; i < n; i++) { // узел внутри коробки
        f *p = S.p + i * 3; if (p[1] <= b[6] || p[1] >= b[7]) continue; const f dx = p[0] - q[0], dz = p[2] - q[1], lx = dx * C - dz * Sn, lz = dx * Sn + dz * C;
        const f a0 = h0 - lx, a1 = h1 + lx, a2 = z0 - lz, a3 = z1 + lz; if (a0 <= 0 || a1 <= 0 || a2 <= 0 || a3 <= 0) continue;
        int e = 0; f d = a0; if (a1 < d) d = a1, e = 1; if (a2 < d) d = a2, e = 2; if (a3 < d) d = a3, e = 3; const f top = b[7] - p[1];
        if (top < d && top < 0.3) { f *v = S.v + i * 3; if (v[1] < 0) v[1] = 0; p[1] += top * 0.1; continue; }
        con(lx, lz, e == 0 ? 1 : e == 1 ? -1 : 0, e == 2 ? 1 : e == 3 ? -1 : 0, d, e, i, i, 0, p);
      }
      // столбы и углы преград против обшивки машины
      for (int g = 0; g < (b[8] > 0 ? 1 : 4); g++) {
        const f r = b[8] > 0 ? b[8] : 0.02, ex = b[8] > 0 ? 0 : g & 1 ? h0 : -h1, ez = b[8] > 0 ? 0 : g & 2 ? z0 : -z1, wx = q[0] + ex * C + ez * Sn, wz = q[1] - ex * Sn + ez * C;
        for (int s2 = 0; s2 < ns; s2++) {
          const int i = sg[s2 * 2], j = sg[s2 * 2 + 1]; const f *a = S.p + i * 3, *c2 = S.p + j * 3; const f y = (a[1] + c2[1]) / 2; if (y < b[6] || y > b[7]) continue;
          const f ux = c2[0] - a[0], uz = c2[2] - a[2], l2 = ux * ux + uz * uz; if (l2 < 1e-4 || l2 > 4) continue; const f t = ((wx - a[0]) * ux + (wz - a[2]) * uz) / l2; if (t < 0 || t > 1) continue;
          const f il = 1 / sq(l2), nx = -uz * il, nz = ux * il, d = (wx - a[0]) * nx + (wz - a[2]) * nz; if (d >= r || d < -0.45) continue; // обшивка обходит машину так, что нормаль смотрит наружу
          const f p[3] = { wx, y, wz }, lnx = -(nx * C - nz * Sn), lnz = -(nx * Sn + nz * C); con(0, 0, lnx, lnz, mn(r - d, 0.05), ab(lnx) > ab(lnz) ? (lnx > 0 ? 0 : 1) : (lnz > 0 ? 2 : 3), i, j, t, p);
        }
      }
    }
    if (dyn) { q[0] += q[3] * dt; q[1] += q[4] * dt; const f a = q[5] * dt; q[2] += a; const f c3 = b[2] - b[3] * a, s3 = b[3] + b[2] * a, l = 1 / sq(c3 * c3 + s3 * s3); b[2] = c3 * l; b[3] = s3 * l; }
  }
}
EX(step) void step(int steps, f dt) {
  const int n = cfg[0];
  for (int k = 0; k < 6; k++) out[k] = 0;
  for (int it = 0; it < steps; it++) {
    f up[3], fw[3], lf[3]; for (int k = 0; k < 3; k++) { fw[k] = S.p[ref[0] * 3 + k] + S.p[ref[1] * 3 + k] - S.p[ref[2] * 3 + k] - S.p[ref[3] * 3 + k]; lf[k] = S.p[ref[0] * 3 + k] - S.p[ref[1] * 3 + k] + S.p[ref[2] * 3 + k] - S.p[ref[3] * 3 + k]; }
    up[0] = fw[1] * lf[2] - fw[2] * lf[1]; up[1] = fw[2] * lf[0] - fw[0] * lf[2]; up[2] = fw[0] * lf[1] - fw[1] * lf[0]; const f ul = 1 / mx(1e-9, sq(up[0] * up[0] + up[1] * up[1] + up[2] * up[2])); for (int k = 0; k < 3; k++) up[k] *= ul;
    for (int i = 0; i < n * 3; i++) F[i] = 0;
    beams(); wheels(dt, up, fw);
    for (int a = 0; a < 2; a++) { // стабилизатор: разница хода левой и правой стойки
      const int l = wn[a * 8 + 2], r = wn[a * 8 + 6]; f e[2], u[2][3]; if (S.broken[l] || S.broken[r]) continue;
      for (int k = 0; k < 2; k++) { const int b = k ? r : l, i = A[b] * 3, j = B[b] * 3; f s = 0; for (int c = 0; c < 3; c++) { u[k][c] = S.p[j + c] - S.p[i + c]; s += u[k][c] * u[k][c]; } s = sq(s); e[k] = s - L0[b]; for (int c = 0; c < 3; c++) u[k][c] /= s; wh[(a * 2 + k) * 24 + 18] = -e[k]; }
      const f q = in[4 + a] * (e[0] - e[1]); for (int k = 0; k < 2; k++) { const int b = k ? r : l; const f s = k ? -q : q; push(A[b], u[k][0] * s, u[k][1] * s, u[k][2] * s); push(B[b], -u[k][0] * s, -u[k][1] * s, -u[k][2] * s); }
    }
    const f *cv = S.v + ref[0] * 3, sp = sq(cv[0] * cv[0] + cv[1] * cv[1] + cv[2] * cv[2]), dr = in[2] * sp / in[6], dw = in[3] * sp * sp / in[6];
    // shortcut: воздух тормозит все узлы одинаково, оторванные детали тоже; своя площадь у детали понадобится, если станет заметно
    for (int i = 0; i < n; i++) { f *v = S.v + i * 3, *q = F + i * 3; for (int k = 0; k < 3; k++) v[k] += (q[k] * im[i] - dr * v[k] - dw * up[k]) * dt; v[1] -= 9.81 * dt; }
    solve(dt, up);
    for (int i = 0; i < n * 3; i++) S.p[i] += S.v[i] * dt;
    for (int i = 0; i < cfg[1]; i++) if (bg[i] && S.group[bg[i]]) S.broken[i] = 1;
  }
}
