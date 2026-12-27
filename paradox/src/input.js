import { clamp, wrapPi } from './util.js';
// Клавиатура, мышь и мультитач. Каждый палец закреплён за своим органом управления, поэтому нажатия не мешают друг другу
export class Input {
  constructor(g) {
    this.g = g; this.k = new Set(); this.steer = 0; this.tw = 0; this.t = { gas: 0, brake: 0, hand: 0 }; this.rewBtn = false; this.rewT = false; this.fingers = new Map(); this.wa = 0;
    const game = { KeyC: 'cam', KeyR: 'restart', KeyE: 'commit', KeyX: 'drop', KeyL: 'lights' };
    addEventListener('keydown', e => {
      if (e.ctrlKey || e.metaKey || e.altKey) return; const play = g.state === 'play'; if (e.code === 'Escape' || e.code === 'KeyP') { if (!e.repeat) g.act(play ? 'pause' : g.state === 'pause' ? 'resume' : g.state === 'levels' ? 'menu' : g.state === 'settings' ? 'back' : ''); return; }
      if (!play) return; if (/^(Arrow|Space)/.test(e.code)) e.preventDefault(); this.k.add(e.code); if (!e.repeat && game[e.code]) g.act(game[e.code]); });
    addEventListener('keyup', e => this.k.delete(e.code)); addEventListener('blur', () => this.clear());
    const cv = document.getElementById('gl'), P = new Map(); let pd = 0;
    cv.addEventListener('pointerdown', e => { cv.setPointerCapture(e.pointerId); P.set(e.pointerId, [e.clientX, e.clientY]); }); cv.addEventListener('pointermove', e => { const p = P.get(e.pointerId); if (!p) return; const dx = e.clientX - p[0], dy = e.clientY - p[1]; p[0] = e.clientX; p[1] = e.clientY; const v = g.view; if (g.state === 'menu') { v.go.yaw -= dx * 0.006; v.go.v = -dx * 0.12; v.go.pitch = clamp(v.go.pitch + dy * 0.003, 0.02, 0.55); } else if (P.size > 1) { const [a, b] = [...P.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (pd) v.orbit.dist *= pd / d; pd = d; } else if (v.mode === 3) { v.orbit.yaw -= dx * 0.006; v.orbit.pitch += dy * 0.005; } });
    for (const n of ['pointerup', 'pointercancel']) cv.addEventListener(n, e => { P.delete(e.pointerId); pd = 0; }); addEventListener('wheel', e => { if (g.state === 'play') g.view.orbit.dist *= Math.exp(e.deltaY * 0.001); }, { passive: true }); addEventListener('contextmenu', e => e.preventDefault());
    for (const el of document.querySelectorAll('.tc')) this.touch(el);
  }
  touch(el) {
    const n = el.dataset.t, g = this.g, ang = e => { const r = el.getBoundingClientRect(); return Math.atan2(e.clientY - r.top - r.height / 2, e.clientX - r.left - r.width / 2); }, ped = e => { const r = el.getBoundingClientRect(); return clamp(1.12 - (e.clientY - r.top) / r.height * 0.75, 0.35, 1); };
    let a0 = 0; const move = e => { if (this.fingers.get(n) !== e.pointerId) return; if (g.state === 'edit') { const p = g.set.layout[n]; p.x = clamp((e.clientX - a0[0]) / innerWidth, 0.04, 0.96); p.y = clamp((e.clientY - a0[1]) / innerHeight, 0.08, 0.92); g.ui.layout(g.set.layout); return; } if (n === 'wheel') { const a = ang(e); this.wa = clamp(this.wa + wrapPi(a - a0), -2, 2); a0 = a; this.tw = clamp(this.wa / 1.55, -1, 1); } else if (n === 'gas' || n === 'brake') this.t[n] = ped(e); };
    el.addEventListener('pointerdown', e => {
      e.preventDefault(); if (this.fingers.has(n)) return; this.fingers.set(n, e.pointerId); el.setPointerCapture(e.pointerId); g.audio.start(); if (g.state === 'edit') { const r = el.getBoundingClientRect(); a0 = [e.clientX - r.left - r.width / 2, e.clientY - r.top - r.height / 2]; g.editPick(n); return; } if (g.state !== 'play') return; el.classList.add('on');
      if (n === 'wheel') a0 = ang(e); else if (n === 'gas' || n === 'brake') this.t[n] = ped(e); else if (n === 'hand') this.t.hand = 1; else if (n === 'rew') this.rewT = true; else g.act(n === 'loop' ? 'commit' : 'cam'); });
    el.addEventListener('pointermove', move); for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(ev, e => { if (this.fingers.get(n) !== e.pointerId) return; this.fingers.delete(n); el.classList.remove('on'); if (n in this.t) this.t[n] = 0; if (n === 'rew') this.rewT = false; });
  }
  clear() { this.k.clear(); this.fingers.clear(); this.t.gas = this.t.brake = this.t.hand = 0; this.rewBtn = this.rewT = false; this.steer = this.wa = this.tw = 0; for (const e of document.querySelectorAll('.tc.on')) e.classList.remove('on'); }
  get rewind() { return this.k.has('KeyQ') || this.rewBtn || this.rewT; }
  get active() { const k = this.k; return this.t.gas > 0 || this.t.brake > 0 || ['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].some(c => k.has(c)); }
  read(dt, out) {
    const k = this.k, h = (a, b) => k.has(a) || k.has(b) ? 1 : 0, kb = h('KeyA', 'ArrowLeft') - h('KeyD', 'ArrowRight'); if (kb) this.steer = clamp(this.steer + clamp(kb - this.steer, -dt * (Math.sign(kb) === Math.sign(this.steer) ? 3.6 : 8), dt * (Math.sign(kb) === Math.sign(this.steer) ? 3.6 : 8)), -1, 1); else this.steer -= clamp(this.steer, -dt * 6, dt * 6);
    if (!this.fingers.has('wheel') && this.wa) { this.wa -= clamp(this.wa, -dt * 9, dt * 9); this.tw = clamp(this.wa / 1.55, -1, 1); } if (this.g.touch && this.wa !== this.wd) { this.wd = this.wa; this.wheel ||= document.querySelector('.t-wheel svg'); this.wheel.style.transform = `rotate(${this.wa}rad)`; }
    out.steer = clamp(this.steer - this.tw, -1, 1); out.thr = Math.max(h('KeyW', 'ArrowUp'), this.t.gas); out.brk = Math.max(h('KeyS', 'ArrowDown'), this.t.brake); out.hb = k.has('Space') || this.t.hand > 0; return out;
  }
}
