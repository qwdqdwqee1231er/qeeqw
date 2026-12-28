import * as THREE from 'three';
import { OC, C } from '../sim.js';
import { U, world, NOISE } from './materials.js';
import { clamp } from '../util.js';
// Частицы: положение считает видеокарта по времени рождения, процессор пишет только новые. Буферы кольцевые
export class FX {
  constructor(scene) {
    const N = this.N = 1600, g = new THREE.BufferGeometry(); this.k = 0; this.lo = N; this.hi = 0; this.limit = N; const A = (n, z) => { const a = new THREE.BufferAttribute(new Float32Array(N * z), z).setUsage(THREE.DynamicDrawUsage); g.setAttribute(n, a); return a; }; this.p = A('position', 3); this.v = A('aV', 3); this.a = A('aA', 4); for (let i = 0; i < N; i++) this.a.array[i * 4] = -99; // aA: рождение, жизнь, размер, тип
    this.u = { ...U, uPx: { value: 800 }, uAmb: { value: new THREE.Color(1, 1, 1) } };
    this.m = new THREE.Points(g, new THREE.ShaderMaterial({ transparent: true, depthWrite: false, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor, uniforms: this.u, vertexShader: `attribute vec3 aV;attribute vec4 aA;uniform float uTime,uPx;varying vec4 vC;varying float vT;
void main(){float t=uTime-aA.x,k=t/aA.y,ty=aA.w;vT=ty;if(k<0.||k>=1.){gl_Position=vec4(2.,2.,2.,0.);gl_PointSize=0.;return;}
float dr=ty<1.5?2.2:ty<2.5?.6:ty<3.5?.8:1.1;vec3 p=position+aV*(1.-exp(-dr*t))/dr;if((ty>1.5&&ty<3.5)||ty>5.5)p.y-=4.4*t*t;else p.y+=.35*t;p.y=max(p.y,position.y-3.);
float s=aA.z*(ty<1.5||(ty>3.5&&ty<5.5)?1.+k*3.2:1.);vec4 mv=viewMatrix*vec4(p,1.);gl_Position=projectionMatrix*mv;if(ty>5.5)s*=.6+.4*sin(t*31.+position.x*90.);gl_PointSize=min(s*uPx/-mv.z,ty>1.5&&ty<2.5?uPx*.011:420.);vC=vec4(k,1.-k,0.,smoothstep(.2,1.2,-mv.z));}`,
      fragmentShader: `varying vec4 vC;varying float vT;uniform vec3 uAmb;${NOISE}
void main(){vec2 q=gl_PointCoord-.5;float r=length(q)*2.;if(r>1.)discard;vec4 c;float n=vnoise(gl_PointCoord*4.+vC.x*3.+vT);
if(vT<.5)c=vec4(vec3(.62),1.)*(.34*vC.y*vC.y);else if(vT<1.5)c=vec4(.56,.47,.34,1.)*(.4*vC.y);else if(vT<2.5){float h=smoothstep(1.,0.,r)*vC.y;gl_FragColor=vec4(vec3(1.,.5,.14)*h*6.,0.);
#include <tonemapping_fragment>
#include <colorspace_fragment>
return;}else if(vT<3.5)c=vec4(vec3(.7,.75,.8),1.)*(.3*vC.y);else if(vT<4.5)c=vec4(vec3(.05),1.)*(.55*vC.y);else if(vT<5.5)c=vec4(vec3(.8),1.)*(.22*vC.y);else{gl_FragColor=vec4((vec3(.55,.68,.7)+.5*n)*uAmb,1.)*step(r,.8);
#include <tonemapping_fragment>
#include <colorspace_fragment>
return;}
c*=smoothstep(1.,.1,r)*(.55+.9*n)*vC.w;gl_FragColor=vec4(c.rgb*uAmb,c.a);
#include <tonemapping_fragment>
#include <colorspace_fragment>
}` })); this.m.frustumCulled = false; this.m.renderOrder = 6; scene.add(this.m);
    // следы шин
    const K = this.K = 2400, s = new THREE.BufferGeometry(); this.sp = new THREE.BufferAttribute(new Float32Array(K * 12), 3).setUsage(THREE.DynamicDrawUsage); this.sa = new THREE.BufferAttribute(new Float32Array(K * 8), 2).setUsage(THREE.DynamicDrawUsage); s.setAttribute('position', this.sp); s.setAttribute('aT', this.sa); const ix = new Uint16Array(K * 6); for (let i = 0; i < K; i++) ix.set([i * 4, i * 4 + 1, i * 4 + 2, i * 4 + 1, i * 4 + 3, i * 4 + 2], i * 6); s.setIndex(new THREE.BufferAttribute(ix, 1)); this.sk = 0; this.last = [null, null, null, null];
    this.skid = new THREE.Mesh(s, world(new THREE.MeshBasicMaterial({ color: 0x050505, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -6 }), q => { q.vertexShader = q.vertexShader.replace('void main() {', 'attribute vec2 aT;varying vec2 vK;void main() {vK=aT;'); q.fragmentShader = q.fragmentShader.replace('void main() {', 'varying vec2 vK;uniform float uTick;void main() {if(vK.y>uTick||vK.y<.5)discard;').replace('#include <opaque_fragment>', 'diffuseColor.a=vK.x*.72;\n#include <opaque_fragment>'); })); this.skid.frustumCulled = false; this.skid.renderOrder = 2; scene.add(this.skid);
    // дождь
    const R = 2600, rp = new Float32Array(R * 6), re = new Float32Array(R * 2); for (let i = 0; i < R; i++) { const x = Math.random() * 34, y = Math.random() * 20, z = Math.random() * 34; rp.set([x, y, z, x, y, z], i * 6); re[i * 2 + 1] = 1; } const rg = new THREE.BufferGeometry(); rg.setAttribute('position', new THREE.BufferAttribute(rp, 3)); rg.setAttribute('aE', new THREE.BufferAttribute(re, 1));
    this.rain = new THREE.LineSegments(rg, new THREE.ShaderMaterial({ transparent: true, depthWrite: false, uniforms: { ...U, uV: { value: new THREE.Vector3() }, uAmb: this.u.uAmb }, vertexShader: 'attribute float aE;uniform float uTime;uniform vec3 uV;varying float vA;void main(){vec3 b=vec3(34.,20.,34.),f=vec3(1.6,-15.,.8);vec3 p=mod(position+f*uTime-cameraPosition,b)-b*.5;vA=(1.-aE*.8)*smoothstep(17.,9.,length(p.xz))*smoothstep(.8,2.2,length(p));p+=cameraPosition-(f-uV)*aE*.034;gl_Position=projectionMatrix*viewMatrix*vec4(p,1.);}', fragmentShader: 'varying float vA;uniform vec3 uAmb;uniform float uRain;void main(){gl_FragColor=vec4(uAmb*.75+.05,vA*.34*min(1.,uRain*1.6));\n#include <tonemapping_fragment>\n#include <colorspace_fragment>\n}' })); this.rain.frustumCulled = false; this.rain.renderOrder = 7; scene.add(this.rain); this.rainN = R;
  }
  quality(p, r) { this.limit = Math.min(this.N, p); this.rain.geometry.setDrawRange(0, Math.min(this.rainN, r) * 2); }
  spawn(ty, x, y, z, vx, vy, vz, size, life) { const i = this.k; this.k = (this.k + 1) % this.limit; this.p.setXYZ(i, x, y, z); this.v.setXYZ(i, vx, vy, vz); this.a.setXYZW(i, U.uTime.value, life, size, ty); this.lo = Math.min(this.lo, i); this.hi = Math.max(this.hi, i + 1); }
  burst(ty, n, x, y, z, sp, size, life, bx = 0, by = 0, bz = 0) { for (let i = 0; i < n * this.limit / this.N; i++) { const a = Math.random() * 6.28, r = Math.random() * sp; this.spawn(ty, x + (Math.random() - 0.5) * 0.4, y, z + (Math.random() - 0.5) * 0.4, bx + Math.cos(a) * r, by + Math.random() * sp * 0.7, bz + Math.sin(a) * r, size * (0.6 + Math.random() * 0.8), life * (0.5 + Math.random() * 0.7)); } }
  event(e) {
    if (e.type === 'glass') return this.burst(6, 70, e.x, e.y, e.z, 4.5, 0.03, 1.1, 0, 1.2); if (e.type === 'puncture') return this.burst(0, 14, e.x, e.y, e.z, 2.6, 0.3, 0.7, 0, 0.6);
    if (e.type === 'hit') { const k = clamp(e.a / 14, 0.15, 2); this.burst(2, 34 * k, e.x, e.y, e.z, 9 * k + 2, 0.05, 0.6, 0, 2); if (e.a > 5) this.burst(1, 9 * k, e.x, e.y - 0.3, e.z, 2.4, 0.6, 1.3); } else if (e.type === 'spark') { if (Math.random() < 0.5) this.burst(2, 5, e.x, e.y, e.z, 3, 0.035, 0.4, 0, 1.4); } else if (e.type === 'sunk') this.burst(3, 90, e.x, -3.3, e.z, 7, 0.5, 1.4, 0, 6); else if (e.type === 'prop') this.burst(1, 4, e.x, e.y, e.z, 2, 0.4, 0.8); else if (e.type === 'part') this.burst(2, 10, e.x, e.y, e.z, 5, 0.04, 0.5, 0, 1);
  }
  wheels(w) { // дым, пыль, брызги и следы из-под колёс, вызывается на каждом шаге симуляции
    const S = w.S, o = OC, sp = w.spec, f = w.fwd(), vx = S[o + C.v], vz = S[o + C.v + 2], v = Math.hypot(vx, vz), Lx = f[2], Lz = -f[0];
    for (let i = 0; i < 4; i++) {
      const sl = S[o + C.slip + i], su = S[o + C.surf + i], ld = S[o + C.load + i], x = S[o] + f[0] * (i < 2 ? sp.wf : sp.wr) + Lx * (i & 1 ? -sp.tw : sp.tw), z = S[o + 2] + f[2] * (i < 2 ? sp.wf : sp.wr) + Lz * (i & 1 ? -sp.tw : sp.tw), y = S[o + 1] - sp.cg + (i < 2 ? sp.wf : sp.wr) * f[1] + 0.03; if (!ld) { this.last[i] = null; continue; }
      const loose = su === 2 || su === 3, wet = su === 1; if (sl > 0.3 && !loose && !wet && Math.random() < Math.min(0.75, sl * 0.5)) this.spawn(0, x, y + 0.12, z, vx * 0.12 + Math.random() - 0.5, 0.6 + Math.random() * 0.7, vz * 0.12 + Math.random() - 0.5, 0.42 + Math.min(1, sl) * 0.35, 1.1 + Math.random()); if (loose && v > 3 && Math.random() < 0.1 + v * 0.02 + sl) this.spawn(1, x, y + 0.1, z, vx * 0.25, 0.8 + Math.random(), vz * 0.25, 0.4, 1.1); if (wet && v > 6 && Math.random() < v * 0.016) this.spawn(3, x, y + 0.05, z, vx * 0.35 + (Math.random() - 0.5) * 2, 1.2 + v * 0.05, vz * 0.35 + (Math.random() - 0.5) * 2, 0.3, 0.5);
      const l = this.last[i]; if ((sl > 0.25 && !wet) || (loose && v > 1)) { const W = 0.1, al = Math.min(1, loose ? 0.35 : 0.25 + sl * 0.6); if (l && Math.hypot(x - l[0], z - l[2]) < 3) { if (Math.hypot(x - l[0], z - l[2]) < 0.22) continue; const dx = (x - l[0]), dz = (z - l[2]), q = Math.hypot(dx, dz), nx = -dz / q * W, nz = dx / q * W, k = this.sk; this.sp.array.set([l[3], l[1], l[4], l[5], l[1], l[6], x + nx, y, z + nz, x - nx, y, z - nz], k * 12); for (let j = 0; j < 4; j++) { this.sa.array[(k * 4 + j) * 2] = al; this.sa.array[(k * 4 + j) * 2 + 1] = S[0]; } this.sk = (k + 1) % this.K; this.skDirty = true; this.last[i] = [x, y, z, x + nx, z + nz, x - nx, z - nz]; } else this.last[i] = [x, y, z, x, z, x, z]; } else this.last[i] = null;
    }
    const heat = S[o + C.temp], wet = S[o + C.cool]; if (wet < 0.985 && wet > 0.01 && heat > 60 && Math.random() < 0.12 + (heat - 60) * 0.006) this.spawn(5, S[o] + f[0] * sp.body.L * 0.4, S[o + 1] + 0.15, S[o + 2] + f[2] * sp.body.L * 0.4, vx * 0.3 + Math.random() - 0.5, 1.5, vz * 0.3 + Math.random() - 0.5, 0.35, 1.8); if (wet < 0.985 && wet > 0.01 && Math.random() < 0.35) this.spawn(3, S[o] + f[0] * sp.body.L * 0.38, S[o + 1] - sp.cg + 0.3, S[o + 2] + f[2] * sp.body.L * 0.38, vx * 0.7, -0.4, vz * 0.7, 0.07, 0.5); // пар и капли из пробитого радиатора
    const en = S[o + C.eng]; if (en > 0.45 && Math.random() < (en - 0.4) * 0.5 && !(S[2 + 3])) this.spawn(en > 0.85 ? 4 : 5, S[o] + f[0] * sp.body.L * 0.36, S[o + 1] + 0.3, S[o + 2] + f[2] * sp.body.L * 0.36, vx * 0.3, 1.1, vz * 0.3, 0.45, 2.2);
  }
  rewound() { this.last.fill(null); }
  reset() { this.a.array.fill(-99); this.a.clearUpdateRanges(); this.a.needsUpdate = true; this.sa.array.fill(0); this.sa.needsUpdate = true; this.rewound(); }
  flush(cam, vel, h, amb) { this.u.uPx.value = h / Math.tan(cam.fov * Math.PI / 360) / 2; this.u.uAmb.value.copy(amb); this.rain.visible = U.uRain.value > 0.03 && cam.position.y > -1.5; this.rain.material.uniforms.uV.value.copy(vel); if (this.lo < this.hi) { for (const a of [this.p, this.v, this.a]) { a.clearUpdateRanges(); a.addUpdateRange(this.lo * a.itemSize, (this.hi - this.lo) * a.itemSize); a.needsUpdate = true; } this.lo = this.N; this.hi = 0; } if (this.skDirty) { this.sp.needsUpdate = this.sa.needsUpdate = true; this.skDirty = false; } }
}
