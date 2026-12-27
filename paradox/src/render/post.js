import * as THREE from 'three';
import { NOISE, U } from './materials.js';
// Постобработка: HDR-буфер, объёмный свет в тумане, свечение, сведение с тональной компрессией
const VS = 'varying vec2 vUv;void main(){vUv=uv;gl_Position=vec4(position.xy,0.,1.);}';
const sh = (f, u, extra = {}) => new THREE.ShaderMaterial({ vertexShader: VS, fragmentShader: f, uniforms: u, depthTest: false, depthWrite: false, toneMapped: false, ...extra });
export class Post {
  constructor(r) {
    this.r = r; this.on = false; this.cam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1); this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2)); this.quad.frustumCulled = false; this.sc = new THREE.Scene(); this.sc.add(this.quad); this.chain = [];
    this.down = sh('varying vec2 vUv;uniform sampler2D t;uniform vec2 px;uniform float th;void main(){vec3 c=texture2D(t,vUv).rgb*4.;for(int i=0;i<4;i++){vec2 o=vec2(i<2?-1.:1.,i==0||i==2?-1.:1.);c+=texture2D(t,vUv+o*px).rgb;}c/=8.;if(th>0.){float l=max(c.r,max(c.g,c.b));c*=smoothstep(th,th*2.6,l);c=min(c,vec3(12.));}gl_FragColor=vec4(c,1.);}', { t: { value: null }, px: { value: new THREE.Vector2() }, th: { value: 0 } });
    this.up = sh('varying vec2 vUv;uniform sampler2D t;uniform vec2 px;void main(){vec3 c=vec3(0.);c+=texture2D(t,vUv+px*vec2(-1.,0.)).rgb+texture2D(t,vUv+px*vec2(1.,0.)).rgb+texture2D(t,vUv+px*vec2(0.,1.)).rgb+texture2D(t,vUv+px*vec2(0.,-1.)).rgb;c+=.5*(texture2D(t,vUv+px*.7).rgb+texture2D(t,vUv-px*.7).rgb+texture2D(t,vUv+px*vec2(.7,-.7)).rgb+texture2D(t,vUv+px*vec2(-.7,.7)).rgb);gl_FragColor=vec4(c/6.,1.);}', { t: { value: null }, px: { value: new THREE.Vector2() } }, { transparent: true, blending: THREE.AdditiveBlending });
    this.lamps = Array.from({ length: 6 }, () => new THREE.Vector4());
    this.vol = sh(`varying vec2 vUv;uniform sampler2D d;uniform mat4 iv;uniform vec3 cp;uniform vec4 lamps[6];uniform vec3 ho[2];uniform vec3 hd;uniform float hi,uTime,dens,uNight;uniform vec3 uSunDir,uSunCol;${NOISE}
float n3(vec3 p){return mix(vnoise(p.xz+floor(p.y)*7.3),vnoise(p.xz+floor(p.y)*7.3+7.3),fract(p.y));}
void main(){float z=texture2D(d,vUv).r;vec4 w=iv*vec4(vUv*2.-1.,z*2.-1.,1.);vec3 r=w.xyz/w.w-cp;float D=min(length(r),70.);r=normalize(r);float st=D/float(STEPS),t=st*fract(52.98*fract(dot(gl_FragCoord.xy,vec2(.0671,.00584))));vec3 a=vec3(0.);float T=1.;
for(int i=0;i<STEPS;i++){vec3 p=cp+r*t;float de=dens*exp(-max(p.y,0.)*.12)*(.45+1.1*n3(p*vec3(.22,.35,.22)+vec3(uTime*.18,0.,uTime*.1)));vec3 L=vec3(0.);
if(uNight>.05)for(int k=0;k<6;k++){vec3 q=lamps[k].xyz-p;float l=dot(q,q);L+=vec3(1.,.66,.34)*lamps[k].w*uNight*1.6*smoothstep(-.1,.75,normalize(q).y)/(1.+l*.32);}
if(hi>.01)for(int k=0;k<2;k++){vec3 q=p-ho[k];float l=length(q),c=dot(q/l,hd);L+=vec3(1.,.93,.8)*hi*smoothstep(.9,.985,c)*smoothstep(1.,7.,l)*.75/(1.+l*l*.012);}
L+=uSunCol*pow(max(dot(r,uSunDir),0.),6.)*.05;a+=L*de*st*T;T*=exp(-de*st*.5);t+=st;}gl_FragColor=vec4(a,1.);}`, { d: { value: null }, iv: { value: new THREE.Matrix4() }, cp: { value: new THREE.Vector3() }, lamps: { value: this.lamps }, ho: { value: [new THREE.Vector3(), new THREE.Vector3()] }, hd: { value: new THREE.Vector3() }, hi: { value: 0 }, dens: { value: 0.02 }, uTime: U.uTime, uNight: U.uNight, uSunDir: U.uSunDir, uSunCol: U.uSunCol });
    this.comp = new THREE.ShaderMaterial({ vertexShader: VS, depthTest: false, depthWrite: false, uniforms: { t: { value: null }, b: { value: null }, v: { value: null }, bi: { value: 0.5 }, vi: { value: 0 }, rew: { value: 0 }, uTime: U.uTime, vol2: { value: new THREE.Vector2() } }, fragmentShader: `varying vec2 vUv;uniform sampler2D t,b,v;uniform float bi,vi,rew,uTime;uniform vec2 vol2;
void main(){vec2 u=vUv;vec3 c;if(rew>.01){vec2 q=u-.5;float k=rew*.012*(1.+3.*dot(q,q));u.x+=sin(u.y*140.+uTime*50.)*.0012*rew;c=vec3(texture2D(t,u+q*k).r,texture2D(t,u).g,texture2D(t,u-q*k).b);}else c=texture2D(t,u).rgb;
c+=texture2D(b,vUv).rgb*bi;if(vi>0.){vec3 s=texture2D(v,vUv).rgb*2.;s+=texture2D(v,vUv+vol2).rgb+texture2D(v,vUv-vol2).rgb+texture2D(v,vUv+vol2*vec2(1.,-1.)).rgb+texture2D(v,vUv-vol2*vec2(1.,-1.)).rgb;c+=s/6.;}
if(rew>.01){float l=dot(c,vec3(.3,.6,.1));c=mix(c,vec3(l)*vec3(.62,.9,1.2),rew*.6);}vec2 e=vUv-.5;c*=1.-dot(e,e)*.42;gl_FragColor=vec4(c,1.);
#include <tonemapping_fragment>
#include <colorspace_fragment>
}` });
  }
  config({ on, bloom, vol, samples }) { this.on = on; this.bloom = bloom; this.volS = vol; this.samples = samples; this.vol.defines = { STEPS: vol || 1 }; this.vol.needsUpdate = true; this.free(); }
  free() { this.rt?.depthTexture?.dispose(); this.rt?.dispose(); this.rt = null; for (const c of this.chain) c.dispose(); this.chain.length = 0; this.vt?.dispose(); this.vt = null; }
  size(w, h) {
    if (!this.on || (this.rt && this.w === w && this.h === h)) return; this.free(); this.w = w; this.h = h; const o = { type: THREE.HalfFloatType, generateMipmaps: false }; this.rt = new THREE.WebGLRenderTarget(w, h, { ...o, samples: this.samples }); if (this.volS) { this.rt.depthTexture = new THREE.DepthTexture(w, h, THREE.UnsignedIntType); this.vt = new THREE.WebGLRenderTarget(w >> 1, h >> 1, { ...o, depthBuffer: false }); }
    for (let i = 0, a = w >> 1, b = h >> 1; i < this.bloom && a > 8 && b > 8; i++, a >>= 1, b >>= 1) this.chain.push(new THREE.WebGLRenderTarget(a, b, { ...o, depthBuffer: false }));
  }
  pass(m, to, clear = true) { this.quad.material = m; this.r.setRenderTarget(to); const c = this.r.autoClear; this.r.autoClear = clear; this.r.render(this.sc, this.cam); this.r.autoClear = c; }
  render(scene, cam, rew) {
    const r = this.r; if (!this.on) { r.setRenderTarget(null); r.render(scene, cam); return; }
    r.setRenderTarget(this.rt); r.render(scene, cam); this.tris = r.info.render.triangles; this.calls = r.info.render.calls; let src = this.rt.texture, sw = this.w, shh = this.h;
    this.chain.forEach((c, i) => { this.down.uniforms.t.value = src; this.down.uniforms.px.value.set(1 / sw, 1 / shh); this.down.uniforms.th.value = i ? 0 : 0.95; this.pass(this.down, c); src = c.texture; sw = c.width; shh = c.height; });
    for (let i = this.chain.length - 1; i > 0; i--) { const c = this.chain[i]; this.up.uniforms.t.value = c.texture; this.up.uniforms.px.value.set(1 / c.width, 1 / c.height); this.pass(this.up, this.chain[i - 1], false); }
    const u = this.comp.uniforms; if (this.volS) { const q = this.vol.uniforms; q.d.value = this.rt.depthTexture; q.iv.value.multiplyMatrices(cam.matrixWorld, cam.projectionMatrixInverse); q.cp.value.copy(cam.position); this.pass(this.vol, this.vt); u.v.value = this.vt.texture; u.vol2.value.set(1.2 / this.vt.width, 1.2 / this.vt.height); } u.vi.value = this.volS ? 1 : 0; u.t.value = this.rt.texture; u.b.value = this.chain[0]?.texture; u.bi.value = 0.2; u.rew.value = rew; this.pass(this.comp, null);
  }
}
