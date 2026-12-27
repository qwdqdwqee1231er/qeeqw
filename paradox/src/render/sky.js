import * as THREE from 'three';
import { U, NOISE, world } from './materials.js';
import { lerp, smooth, clamp } from '../util.js';
// Время суток: солнце, цвета неба, тумана и окружающего света по высоте солнца
const K = [ // высота, зенит, горизонт, солнце, сила солнца, рассеянный свет
  [-0.3, 0x070a12, 0x161a22, 0x8fa8d8, 0.55, 0.42], [-0.08, 0x101a30, 0x3a3440, 0x8fa8d8, 0.35, 0.42], [0.02, 0x2a3c5e, 0xb0714c, 0xff8a4a, 0.7, 0.45], [0.16, 0x4f7299, 0xd7ac86, 0xffbd85, 2.4, 0.7], [0.45, 0x4d80b4, 0xb9c8d2, 0xfff0dc, 3.6, 0.95], [1, 0x3f78b4, 0xb6cad8, 0xfffaf0, 4.0, 1.05]];
const a = new THREE.Color(), b = new THREE.Color();
export class Sky {
  constructor(scene, renderer) {
    this.scene = scene; this.r = renderer; this.zen = new THREE.Color(); this.hor = new THREE.Color(); this.sunC = new THREE.Color(); this.dir = new THREE.Vector3(0, 1, 0); this.cloud = { value: 0.4 };
    this.mat = new THREE.ShaderMaterial({ side: THREE.BackSide, depthWrite: false, depthTest: false, uniforms: { ...U, uZ: { value: this.zen }, uH: { value: this.hor }, uC: this.cloud, uTrue: { value: new THREE.Vector3() }, uSC: { value: this.sunC } },
      vertexShader: 'varying vec3 vD;void main(){vD=position;vec4 p=projectionMatrix*mat4(mat3(viewMatrix))*vec4(position,1.);gl_Position=p.xyww;}',
      fragmentShader: `varying vec3 vD;uniform vec3 uZ,uH,uSunDir,uTrue,uSC,uFogC;uniform vec2 uFog;uniform float uC,uTime,uNight;${NOISE}
void main(){vec3 d=normalize(vD);float y=max(d.y,0.);vec3 c=mix(uH,uZ,1.-pow(1.-y,3.2));float s=max(dot(d,uTrue),0.);c+=uSC*(pow(s,900.)*14.+pow(s,60.)*.35+pow(s,7.)*.1);
if(uNight>.2&&d.y>.02){vec2 g=d.xz/(d.y+.35)*90.;float st=h21(floor(g));vec2 f=fract(g)-.5;c+=step(.985,st)*smoothstep(.22,.0,length(f))*uNight*.9*smoothstep(.02,.3,d.y);float m=max(dot(d,uSunDir),0.);c+=vec3(.8,.88,1.)*smoothstep(.99955,.9997,m)*uNight*2.;}
if(d.y>.01){vec2 p=d.xz/(d.y+.12)*1.5+uTime*.004;float n=vnoise(p)*.5+vnoise(p*2.1+4.)*.27+vnoise(p*4.3+9.)*.15+vnoise(p*9.+2.)*.08;float k=smoothstep(1.-uC,1.35-uC,n+.28)*smoothstep(.01,.2,d.y);vec3 cc=mix(uH*.75+uZ*.3,uSC*.3+uH*.8,smoothstep(.7,.35,n));c=mix(c,cc,k*.85);}
c=mix(c,uFogC,exp(-max(d.y,0.)*mix(22.,5.,clamp(uFog.x*140.,0.,1.))));gl_FragColor=vec4(c,1.);
#include <tonemapping_fragment>
#include <colorspace_fragment>
}` });
    this.mesh = new THREE.Mesh(new THREE.SphereGeometry(1, 24, 16), this.mat); this.mesh.frustumCulled = false; this.mesh.renderOrder = -10; scene.add(this.mesh);
    this.sun = new THREE.DirectionalLight(0xffffff, 3); this.sun.shadow.bias = -0.0004; this.sun.shadow.normalBias = 0.05; scene.add(this.sun, this.sun.target);
    this.hemi = new THREE.HemisphereLight(0xffffff, 0x555048, 0.4); scene.add(this.hemi);
    this.pm = new THREE.PMREMGenerator(renderer); this.envScene = new THREE.Scene(); this.envMesh = new THREE.Mesh(this.mesh.geometry, this.mat); this.envScene.add(this.envMesh); const gnd = new THREE.Mesh(new THREE.CircleGeometry(4, 24).rotateX(-Math.PI / 2), this.gm = new THREE.MeshBasicMaterial({ color: 0x333333 })); gnd.position.y = -0.4; this.envScene.add(gnd); this.lastEnv = -99; this.env = null; this.shadowR = 60;
  }
  set(hour, wet, rain, fog) {
    const h = ((hour % 24) + 24) % 24, el = Math.sin((h - 6) / 12 * Math.PI), az = (h - 12) / 12 * Math.PI * 0.8 + 0.5; let i = 0; while (i < K.length - 2 && el > K[i + 1][0]) i++;
    const p = K[i], q = K[i + 1], t = clamp((el - p[0]) / (q[0] - p[0]), 0, 1), over = clamp(rain * 0.8 + fog * 0.25, 0, 0.85), col = (k, out) => out.copy(a.setHex(p[k])).lerp(b.setHex(q[k]), t); col(1, this.zen); col(2, this.hor); col(3, this.sunC);
    const night = smooth(0.12, -0.1, el), ce = Math.cos(Math.max(0.12, Math.abs(el)) * 1.05); this.mat.uniforms.uTrue.value.set(Math.sin(az) * Math.sqrt(1 - Math.min(0.97, el * el)), el, -Math.cos(az) * Math.sqrt(1 - Math.min(0.97, el * el))).normalize();
    this.dir.set(Math.sin(az) * ce, Math.max(0.2, el > -0.06 ? el : 0.75), -Math.cos(az) * ce).normalize(); // ночью светит луна
    const grey = a.setRGB(0.5, 0.52, 0.55).multiplyScalar(lerp(0.75, 0.05, night)); this.zen.lerp(grey, over); this.hor.lerp(grey, over * 0.8); this.cloud.value = clamp(0.35 + rain * 0.6 + fog * 0.15, 0, 0.95);
    const I = lerp(p[4], q[4], t) * (1 - over * 0.75); this.sun.color.copy(this.sunC); this.sun.intensity = I; this.hemi.intensity = lerp(p[5], q[5], t) * 0.45; this.hemi.color.copy(this.zen).lerp(this.hor, 0.5).lerp(b.setHex(0xffffff), 0.3); this.sunC.multiplyScalar(night > 0.9 ? 0 : 1 - over);
    U.uNight.value = Math.max(night, smooth(0.25, 0.02, el) * 0.8, over * 0.35); U.uWet.value = wet; U.uRain.value = rain; U.uSunDir.value.copy(this.dir); U.uSunCol.value.copy(this.sunC).multiplyScalar(Math.min(1, I)); U.uFogC.value.copy(this.hor).lerp(this.zen, 0.15).multiplyScalar(lerp(1, 1.25, night)); U.uFog.value.set(0.0011 + fog * 0.0055 + rain * 0.0022, 0.022);
    this.gm.color.copy(this.hor).multiplyScalar(0.32); this.night = night; this.envI = lerp(p[5], q[5], t);
    if (Math.abs(h - this.lastEnv) > 0.4 || this.lw !== rain * 9 + fog) { this.lastEnv = h; this.lw = rain * 9 + fog; const old = this.env; this.env = this.pm.fromScene(this.envScene, 0.02, 0.1, 10); this.scene.environment = this.env.texture; old?.dispose(); }
    this.scene.environmentIntensity = 0.75;
  }
  follow(x, y, z) { // тень следует за игроком шагами в один тексель, чтобы края не мерцали
    const s = this.sun, R = this.shadowR, st = 2 * R / Math.max(256, s.shadow.mapSize.x) * 4; x = Math.round(x / st) * st; z = Math.round(z / st) * st; s.target.position.set(x, y, z); s.position.set(x, y, z).addScaledVector(this.dir, 160); s.target.updateMatrixWorld();
  }
  shadow(size, R) { const s = this.sun; s.castShadow = size > 0; this.shadowR = R; if (!size) return; s.shadow.mapSize.set(size, size); s.shadow.map?.dispose(); s.shadow.map = null; const c = s.shadow.camera; c.left = c.bottom = -R; c.right = c.top = R; c.near = 10; c.far = 330; c.updateProjectionMatrix(); }
}
