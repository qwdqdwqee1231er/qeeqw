import { World, OT, T, W, DT, LOOP, NT, NP } from './sim.js';
import { LEVELS } from './levels.js';
import { CARS } from './cars.js';
import { View, QUALITY, CAMS } from './render/view.js';
import { UI, LAYOUT, num, plural } from './ui.js';
import { Audio } from './audio.js';
import { Input } from './input.js';
import * as store from './store.js';
import { clamp } from './util.js';
import { useSoft } from './soft.js';
import core from '../soft/softbody.wasm';
import jbeam from '../vehicles/car.jbeam';

const copy = o => JSON.parse(JSON.stringify(o)), $ = s => document.querySelector(s), touch = matchMedia('(pointer:coarse)').matches;
class Game {
  constructor() { this.touch = touch; this.state = 'load'; this.TR = { o: OT, s: T.size, n: NT + NP }; this.set = { q: touch ? 1 : 2, phys: touch ? 1 : 2, fps: touch ? 30 : 60, adapt: true, showFps: false, assist: true, vol: 0.7, hour: 17, day: 20, rain: 0, wet: 0, fog: 0.2, car: 0, crashV: 100, crashW: 'wall', layout: copy(LAYOUT) }; this.prog = { open: 1, best: {} }; this.inp = { steer: 0, thr: 0, brk: 0, hb: false, assist: true }; this.acc = 0; this.last = 0; this.audio = new Audio(); }
  async init() {
    this.persistent = await store.init(); const s = await store.get('set'), p = await store.get('prog'); if (s) { for (const k in this.set) if (typeof s[k] === typeof this.set[k]) this.set[k] = s[k]; this.set.layout = { ...copy(LAYOUT), ...s.layout }; } if (p && p.best) this.prog = { open: clamp(p.open | 0, 1, 5), best: p.best }; this.set.q = clamp(this.set.q | 0, 0, 3); this.set.phys = clamp(this.set.phys | 0, 0, 2); this.set.car = clamp(this.set.car | 0, 0, CARS.length - 1);
    if (touch) document.documentElement.classList.add('touch'); this.ui = new UI(this); await document.fonts?.ready; await new Promise(r => setTimeout(r, 30)); const cv = $('#gl');
    useSoft(await WebAssembly.compile(core), jbeam); this.world = new World(); this.view = new View(cv, this.set.q); this.view.setCity(this.world.city); this.input = new Input(this); this.audio.vol = this.set.vol; this.ui.layout(this.set.layout);
    addEventListener('resize', () => { this.view.resize(); this.ui.layout(this.set.layout); this.ui.tkey = ''; }); document.addEventListener('visibilitychange', () => { if (document.hidden) { if (this.state === 'play') this.act('pause'); this.audio.x?.suspend().catch(() => {}); } else this.audio.x?.resume().catch(() => {}); });
    cv.addEventListener('webglcontextlost', e => { e.preventDefault(); this.dead = true; }); cv.addEventListener('webglcontextrestored', () => location.reload()); this.menu(); requestAnimationFrame(t => { this.last = t; this.loop(t); });
  }
  save() { clearTimeout(this.sv); this.sv = setTimeout(() => store.set('set', this.set), 300); }
  menu() { this.state = 'menu'; this.back = 'menu'; this.view.openGarage(this.set.car); this.ui.show('menu'); this.input.clear(); }
  open(id, state = id) { this.state = state; this.ui.show(id); }
  play() { this.state = 'play'; this.back = 'pause'; this.ui.show('hud'); this.input.clear(); document.activeElement?.blur?.(); this.acc = 0; }
  start(mode, level = 0) {
    const s = this.set, w = this.world; this.full(); w.start({ mode, level, car: s.car, seed: mode === 'free' ? (Date.now() & 0xffff) + 1 : 7, wet: s.wet, phys: s.phys }); this.tries = 1; this.run = { mode, level }; const l = w.level; this.env = l ? { hour: l.hour, rain: l.rain, fog: l.fog, rate: 0 } : { hour: s.hour, rain: s.rain, fog: s.fog, rate: s.day }; this.view.start(w, this.env); this.lights = undefined; this.hold = this.stop = false; this.over = 0; this.ui.hud(w); this.play(); this.queue = l ? [l.text, this.hintText()] : mode === 'free' ? ['Город открыт. Последние 45 секунд можно отмотать назад.'] : []; if (!this.taught && mode !== 'crash') { this.taught = true; if (!this.prog.best[1]) this.queue.unshift(touch ? 'Крутите руль слева, педали справа. «Назад» перематывает время, «Копия» записывает поездку' : 'WASD или стрелки: ехать. Пробел: ручник. C: камера. Q: назад во времени. E: записать копию'); } this.ui.hint(''); this.hintAt = 0.01;
  }
  full() { if (!touch || document.fullscreenElement) return; try { document.documentElement.requestFullscreen?.({ navigationUI: 'hide' })?.then(() => screen.orientation?.lock?.('landscape')?.catch(() => {})).catch(() => {}); } catch { /* встроенная страница может запретить полный экран */ } }
  fresh(msg, warn) { this.hold = this.stop = false; this.over = 0; this.acc = 0; this.view.fx.reset(); this.view.cd = 6; const f = this.world.fwd(); this.view.cyaw = Math.atan2(f[0], f[2]); this.view.vel.set(0, 0, 0); this.view.settle(); this.ui.hud(this.world); this.input.steer = 0; if (msg) this.ui.hint(msg, warn); this.queue = this.world.level ? [this.hintText()] : []; this.hintAt = msg ? 4 : 0.01; }
  hintText() { const l = this.world.level; return l.hints[Math.min(this.world.ghosts.length, l.hints.length - 1)]; }
  tip() { const t = this.queue?.shift(); if (!t) return; const s = Math.max(4, t.length * 0.075); this.ui.hint(t, false, s * 1000); this.hintAt = s + 0.5; } // подсказки идут по очереди и держатся столько, сколько нужно на чтение
  commit(auto) { const w = this.world, l = w.level; if (!l) return; if (w.tick < 30 && !auto) return; if (w.commit()) { this.tries++; this.audio.tone(300, 1200, 0.5, 0.12); this.fresh(`Копия ${w.ghosts.length} записана и повторит эту поездку`); } else { if (auto) { w.reset(); this.tries++; this.fresh('Время вышло. Все копии заняты, поэтому попытка не сохранена', true); } else this.ui.hint('Все копии заняты. Уберите одну, чтобы записать новую', true); } }
  act(a, d = {}) {
    const w = this.world, s = this.set, u = this.ui; if (a !== 'wipe') this.wiping = false;
    switch (a) {
      case 'continue': return this.start('level', this.prog.open); case 'levels': return this.open('levels'); case 'level': return this.start('level', +d.n); case 'free': return this.start('free'); case 'crash': return this.start('crash');
      case 'menu': this.audio.frame(null, false); return this.menu(); case 'settings': return this.open('settings'); case 'back': return this.back === 'pause' ? this.act('pause') : this.menu();
      case 'carPrev': case 'carNext': s.car = (s.car + (a === 'carNext' ? 1 : CARS.length - 1)) % CARS.length; this.view.openGarage(s.car); u.car(); return this.save();
      case 'pause': $('#pt').textContent = w.level ? `Уровень ${w.level.id}, «${w.level.name}». ${w.level.text}` : w.mode === 'free' ? 'Свободный режим' : 'Краш-тест'; this.open('pause'); return this.audio.frame(null, false); case 'resume': return this.play();
      case 'commit': return this.commit(false); case 'restart': w.reset(); if (w.level) this.tries++; if (this.state !== 'play') this.play(); return this.fresh('Попытка начата заново');
      case 'fresh': case 'again': return this.start(this.run.mode, this.run.level); case 'next': return this.start('level', Math.min(LEVELS.length, w.level.id + 1));
      case 'drop': { const n = w.ghosts.length; if (!w.dropGhost()) return u.hint('Копий пока нет', false, 1500); this.tries++; if (this.state !== 'play') this.play(); return this.fresh(`Копия ${n} убрана`); }
      case 'cam': this.view.mode = (this.view.mode + 1) % CAMS.length; if (this.view.mode === 3) { this.view.orbit.yaw = this.view.cyaw + Math.PI; this.view.orbit.dist = 8; } return u.camName(this.view.mode); case 'lights': this.lights = !(this.lights ?? this.view.lit); return;
      case 'launch': w.launch(s.crashV, s.crashW); return this.fresh(); case 'crashSet': return u.mini(false); case 'crashWhat': s.crashW = d.v; u.crash(); return this.save();
      case 'opt': { const v = d.v === 'true' ? true : d.v === 'false' ? false : +d.v; this.option(d.k, v); return u.settings(); }
      case 'edit': this.open('edit'); u.layout(s.layout); return this.editPick('wheel'); case 'edReset': s.layout = copy(LAYOUT); u.layout(s.layout); return this.editPick(this.pick); case 'edDone': this.save(); return this.open('settings');
      case 'wipe': if (!this.wiping) { this.wiping = true; $('[data-a=wipe]').textContent = 'Точно стереть? Нажмите ещё раз'; return; } this.wiping = false; this.prog = { open: 1, best: {} }; store.set('prog', this.prog); return u.settings();
    }
  }
  option(k, v) { const s = this.set; s[k] = v; if (k === 'q') { this.view.setQuality(v); if (this.back === 'menu') this.view.openGarage(s.car); } if (k === 'vol') this.audio.volume(v); if (k === 'adapt' && !v) { this.view.ad = 1; this.view.resize(); } if (this.env && !this.world.level) { const e = this.env; if (k === 'hour') e.hour = v - (e.rate * this.world.tick / 216000) % 24; if (k === 'day') { e.hour += (e.rate - v) * this.world.tick / 216000; e.rate = v; } if (k === 'rain') e.rain = v; if (k === 'fog') e.fog = v; } this.save(); }
  editPick(n) { this.pick = n; for (const e of document.querySelectorAll('.tc')) e.classList.toggle('sel', e.dataset.t === n); const r = $('#eds'); r.value = this.set.layout[n].s; r.oninput = () => { this.set.layout[n].s = +r.value; this.ui.layout(this.set.layout); }; }
  scrub(u, phase) { if (this.state !== 'play') return; const w = this.world, t = clamp((w.level ? 0 : w.tail) + u * LOOP, w.tail, w.head); this.scr = phase < 2; this.hold = true; w.seek(t); this.after(); if (phase === 2) this.ui.hint(this.touch ? 'Нажмите газ, чтобы ехать с этого момента' : 'Поезжайте, и время пойдёт с этого момента', false, 4000); }
  nudge(d) { const w = this.world; this.hold = true; w.seek(w.tick + d); this.after(); }
  after() { const S = this.world.S; this.stop = !!(S[W.par] || S[W.sunk] || S[W.done]); this.view.fx.rewound(); this.over = 0; this.acc = 0; }
  events() {
    const w = this.world; for (const e of w.ev) {
      this.view.fx.event(e); if (e.type === 'hit') { this.audio.hit(e.a); if (e.b === undefined || e.b >= 0) this.view.shake = Math.min(1.4, this.view.shake + e.a * 0.05); if (navigator.vibrate && touch && e.a > 3) navigator.vibrate(Math.min(120, e.a * 6)); } else if (e.type === 'press') this.audio.tone(420, 640, 0.14, 0.14, 'triangle'); else if (e.type === 'move') this.audio.tone(90, 140, 0.5, 0.12, 'sawtooth'); else if (e.type === 'part') this.audio.hit(4); else if (e.type === 'glass') this.audio.glass(); else if (e.type === 'puncture') this.audio.tone(900, 120, 0.7, 0.1, 'sawtooth');
      else if (e.type === 'paradox') { this.stop = true; const m = w.mech[w.S[W.parM]]; this.audio.tone(700, 60, 0.9, 0.2, 'sawtooth'); this.ui.hint(`Парадокс: копия ${w.S[W.par]} не может проехать, ${m?.t === 'bridge' ? 'мост убран' : m?.t === 'lift' ? 'лифта нет на месте' : `ворота ${m?.id} закрыты`}. Отмотайте назад`, true, 0); } else if (e.type === 'sunk') { this.sink = 1.1; this.audio.hit(12); } else if (e.type === 'finish') this.won();
    } w.ev.length = 0;
  }
  won() { const w = this.world, l = w.level, t = w.tick / 60, b = this.prog.best[l.id], better = !b || this.tries < b.tries || (this.tries === b.tries && t < b.time); this.stop = true; if (better) this.prog.best[l.id] = { tries: this.tries, time: Math.round(t * 100) / 100 }; this.prog.open = Math.max(this.prog.open, Math.min(LEVELS.length, l.id + 1)); this.saved = store.set('prog', this.prog); for (const [i, f] of [523, 659, 784, 1046].entries()) setTimeout(() => this.audio.tone(f, f, 0.35, 0.12, 'triangle'), i * 110); this.end = 0.9; }
  endCard() { const w = this.world, l = w.level, last = l.id === LEVELS.length, b = this.prog.best[l.id]; this.state = 'done'; this.audio.frame(null, false); this.ui.finish(w, { title: last ? 'Петля разомкнута' : 'Уровень пройден', text: last ? 'Все пять парадоксов решены.' : `Дальше: «${LEVELS[l.id].name}».`, rows: [['Попыток', this.tries], ['Время последней', num(w.tick / 60, 1) + ' с'], ['Лучший результат', `${b.tries} ${plural(b.tries, 'попытка', 'попытки', 'попыток')}, ${num(b.time, 1)} с`]], btns: last ? [['levels', 'К уровням'], ['again', 'Пройти ещё раз']] : [['next', 'Следующий уровень'], ['again', 'Пройти ещё раз'], ['levels', 'К уровням']] }); }
  loop(now) {
    requestAnimationFrame(t => this.loop(t)); if (this.dead) return; const cap = this.set.fps, el = now - this.last; if (cap && el < 1000 / cap - 3) return; this.last = now; this.frame(Math.min(0.1, el / 1000), el);
  }
  frame(dt, ms) { // один кадр: сначала шаги симуляции по 1/60 с, потом отрисовка
    const st = this.state, w = this.world, v = this.view; if (st === 'menu' || st === 'levels' || (st === 'settings' && this.back === 'menu') || (st === 'edit' && this.back === 'menu')) { if (st === 'menu') v.renderGarage(dt); return this.meter(ms); }
    if (st !== 'play') { if (st === 'settings' || st === 'edit') v.render(dt, 0, { still: true, lights: this.lights }); return; }
    const I = this.input; let f = 0, rew = false; I.read(dt, this.inp); this.inp.assist = this.set.assist;
    if (I.rewind && !this.scr) { rew = true; this.rs = Math.min(5, (this.rs || 1.4) + dt * 1.6); this.rp = Math.max(w.tail, (this.rp ?? w.tick) - dt * 60 * this.rs); w.seek(this.rp); this.after(); this.hold = true; this.ui.hint('', false); if (now10(this)) this.audio.tone(900, 500, 0.09, 0.03); }
    else { this.rp = null; this.rs = 1.4; if (this.hold && !this.scr && !this.stop && I.active) { this.hold = false; this.acc = 0; }
      if (!this.hold && !this.stop) { this.acc += dt; let n = 0; while (this.acc >= DT && n < 7 && !this.stop) { w.step(this.inp); v.fx.wheels(w); this.events(); this.acc -= DT; n++; if (w.level && w.tick >= LOOP && !this.stop) { this.commit(true); break; } } if (n === 7) this.acc = 0; f = this.stop ? 0 : this.acc / DT; } }
    if (this.stop && !rew) { if (this.end && (this.end -= dt) <= 0) { this.end = 0; return this.endCard(); } if (w.S[W.sunk]) { if (!this.over) { this.over = 1; this.ui.hint(this.touch ? 'Машина ушла под воду. Отмотайте время назад' : 'Машина ушла под воду. Отмотайте назад клавишей Q', true, 0); } } }
    if (this.sink && !this.stop) { this.sink -= dt; if (this.sink <= 0) { this.sink = 0; this.stop = true; } } if (this.hintAt && !this.hold) { this.hintAt -= dt; if (this.hintAt <= 0) { this.hintAt = 0; this.tip(); } }
    v.render(dt, f, { lights: this.lights, rew: rew || this.scr, still: this.hold }); this.ui.frame(w, dt); this.audio.frame(w, !rew && !this.hold && !this.stop, this.env.rain, v.mode === 1); this.meter(ms);
    if (this.set.adapt && !this.hold) { v.adapt(ms, this.set.fps || 60); if (v.ad <= 0.5 && v.ft > 1300 / (this.set.fps || 60) && this.set.q > 0) { if ((this.slow = (this.slow || 0) + dt) > 4) { this.slow = 0; this.option('q', this.set.q - 1); this.ui.hint(`Кадры не успевают. Графика снижена: ${QUALITY[this.set.q].name.toLowerCase()}`, false, 4000); } } else this.slow = 0; }
  }
  meter(ms) { const e = $('#fps'); if (e.hidden === this.set.showFps) e.hidden = !this.set.showFps; if (!this.set.showFps) return; this.mn = (this.mn || 0) + 1; this.ms = (this.ms || 0) + ms; if (this.ms > 500) { e.textContent = `${Math.round(this.mn / this.ms * 1000)} кадр/с, ${this.view.W}×${this.view.H}, ${num(this.view.tris / 1000)} тыс. треугольников, ${this.view.calls} вызовов`; this.mn = this.ms = 0; } }
}
let r10 = 0; const now10 = () => { const t = performance.now(); if (t - r10 < 90) return false; r10 = t; return true; };
const game = globalThis.paradox = new Game(); game.init().catch(e => { console.error(e); const p = $('#load p'); if (p) p.textContent = 'Не удалось запустить 3D: нужен браузер с WebGL 2 и включённым ускорением графики.'; });
