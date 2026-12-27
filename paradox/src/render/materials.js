import * as THREE from 'three';
// Общие величины для всех шейдеров мира
export const U = { uTime: { value: 0 }, uTick: { value: 0 }, uNight: { value: 0 }, uWet: { value: 0 }, uRain: { value: 0 }, uSunDir: { value: new THREE.Vector3(0, 1, 0) }, uSunCol: { value: new THREE.Color() }, uFogC: { value: new THREE.Color() }, uFog: { value: new THREE.Vector2(0.002, 0.03) }, uTex: { value: null }, uRefl: { value: null }, uReflM: { value: new THREE.Matrix4() }, uReflOn: { value: 0 }, uMask: { value: null }, uAlert: { value: 0 } };
export const NOISE = `
float h21(vec2 p){p=fract(p*vec2(123.34,456.21));p+=dot(p,p+45.32);return fract(p.x*p.y);}
float vnoise(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h21(i),h21(i+vec2(1,0)),f.x),mix(h21(i+vec2(0,1)),h21(i+vec2(1,1)),f.x),f.y);}`;
export const FOG = `
uniform vec3 uSunDir,uSunCol,uFogC;uniform vec2 uFog;
vec3 applyFog(vec3 c,vec3 ray){float d=length(ray);vec3 r=ray/max(d,1e-4);float ky=uFog.y*r.y*d,e=abs(ky)<1e-3?1.:(1.-exp(-ky))/ky;float f=1.-exp(-uFog.x*d*exp(-uFog.y*max(cameraPosition.y,0.))*e);
vec3 fc=uFogC+uSunCol*pow(max(dot(r,uSunDir),0.),10.)*.35;return mix(c,fc,clamp(f,0.,1.));}`;
// Каждый материал мира получает туман, посчитанный до тональной компрессии, и доступ к общим величинам
export function world(m, edit) {
  m.onBeforeCompile = s => {
    Object.assign(s.uniforms, U);
    s.vertexShader = 'varying vec3 vRay;\n' + s.vertexShader.replace('#include <project_vertex>', '#include <project_vertex>\nvRay=mvPosition.xyz*mat3(viewMatrix);');
    s.fragmentShader = ('varying vec3 vRay;\n' + FOG + '\n' + s.fragmentShader).replace('#include <fog_fragment>', '').replace('#include <opaque_fragment>', '#include <opaque_fragment>\ngl_FragColor.rgb=applyFog(gl_FragColor.rgb,vRay);');
    edit?.(s);
  };
  m.customProgramCacheKey = () => 'w' + (edit ? edit.toString().length + edit.toString().slice(0, 400) : ''); return m;
}
// Материал города: слой текстуры, шероховатость, металл и свечение приходят из вершин, мокрый слой и лужи считаются в шейдере
export function cityMaterial(opts = {}) {
  return world(new THREE.MeshStandardMaterial({ vertexColors: true, ...opts }), s => {
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute vec4 aP;attribute vec2 aUv;varying vec4 vP;varying vec2 vU;varying vec3 vN;varying vec3 vW;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvP=aP;vU=aUv;vN=normal;vW=position;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nprecision highp sampler2DArray;uniform sampler2DArray uTex;uniform sampler2D uRefl;uniform mat4 uReflM;uniform float uTime,uNight,uWet,uRain,uReflOn;varying vec4 vP;varying vec2 vU;varying vec3 vN;varying vec3 vW;float gWet,gPud,gMask,gWater;vec2 gRip;' + NOISE)
      .replace('#include <color_fragment>', `#include <color_fragment>
gWater=step(15.5,vP.x);float lay=gWater>.5?0.:vP.x;vec4 tx=texture(uTex,vec3(vU,floor(lay+.5)));gMask=tx.a;diffuseColor.rgb*=tx.rgb;
float up=smoothstep(.85,.97,vN.y);gWet=uWet*up*step(-1.,vW.y);gPud=gWet>0.?smoothstep(.42,.7,vnoise(vW.xz*.16)*.7+vnoise(vW.xz*.9)*.3)*gWet:0.;if(gWater>.5){gWet=1.;gPud=1.;}
diffuseColor.rgb*=1.-.5*gWet*(1.-gWater);diffuseColor.rgb*=.86+.28*vnoise(vW.xz*.07+vW.y*.05);`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor=mix(vP.y,.1,gMask);roughnessFactor=mix(roughnessFactor,mix(.3,.045,gPud),gWet);')
      .replace('#include <metalnessmap_fragment>', 'float metalnessFactor=vP.z*(1.-gMask);')
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
gRip=vec2(0.);if(gPud>.01){float a=gWater>.5?.09:.012+.03*uRain;vec2 q=vW.xz*(gWater>.5?.6:2.2);gRip=vec2(vnoise(q+uTime*vec2(.7,.3))-.5,vnoise(q.yx-uTime*vec2(.4,.8)+7.)-.5)*a*2.;
if(uRain>.05&&gWater<.5){vec2 c=floor(vW.xz*3.),f=fract(vW.xz*3.)-.5;float r=h21(c),t=fract(uTime*1.3+r*7.);vec2 o=(vec2(h21(c+3.),h21(c+9.))-.5)*.5;float d=length(f-o);gRip+=normalize(f-o+1e-3)*sin((d-t*.5)*50.)*smoothstep(.12,.0,abs(d-t*.5))*(1.-t)*.16*uRain;}
normal=normalize(normal+(viewMatrix*vec4(gRip.x,0.,gRip.y,0.)).xyz);}`)
      .replace('#include <emissivemap_fragment>', `
{vec2 id=floor(vU*2.)+floor(vP.w+.02)*17.;float r=h21(id),on=step(r,mix(.02,.46,uNight));vec3 warm=mix(vec3(1.,.72,.4),vec3(.75,.86,1.),step(.8,h21(id+5.)));float win=step(5.5,vP.x)*step(vP.x,8.5);
totalEmissiveRadiance+=win*gMask*on*warm*(.25+.75*h21(id+2.))*mix(.25,1.15,uNight);float em=max(0.,vP.w-floor(vP.w+.02))*2.;totalEmissiveRadiance+=em*tx.rgb*tx.rgb*vColor.rgb*(vP.x<.5?1.6:gMask*mix(.35,1.7,uNight));}`)
      .replace('#include <opaque_fragment>', `
if(uReflOn>.5&&gWet>.01&&abs(vW.y)<.4){vec4 p=uReflM*vec4(vW.x,0.,vW.z,1.);vec2 q=p.xy/p.w+gRip*.35;vec3 v=normalize(vRay);float fr=.03+.97*pow(1.-clamp(-v.y,0.,1.),5.);vec3 rc=texture2D(uRefl,q).rgb;if(gPud<.6)rc=(rc+texture2D(uRefl,q+vec2(0.,.012)).rgb+texture2D(uRefl,q-vec2(0.,.012)).rgb+texture2D(uRefl,q+vec2(0.,.026)).rgb)*.25;outgoingLight=mix(outgoingLight,rc,clamp(fr*1.6,0.,.85)*gWet*mix(.45,1.,gPud));}
#include <opaque_fragment>`);
  });
}
